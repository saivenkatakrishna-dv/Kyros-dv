#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
run_regression.py -- regression runner for the usb_pl UVM testbench (Xcelium).

Run it from the sim/ directory:

    cd usb_pl/sim
    python3 ../scripts/run_regression.py --tags smoke --jobs 4
    python3 ../scripts/run_regression.py --all --jobs 8 --cov

What it does
  * reads the test list and the configurations from  ../config/regression_tests.csv
  * expands every row into one job per speed (ls / fs / hs) and per seed
  * runs one xrun per job (in parallel with --jobs), each with its own log
  * decides PASS / FAIL from the UVM report summary (UVM_ERROR / UVM_FATAL counts)
  * optionally collects code coverage (--cov) and merges it with imc
  * writes summary.txt, summary.csv, results_by_plan.csv, junit.xml, jobs.json

Needs only Python 3.6 or newer and the standard library (openpyxl is optional,
only for --update-xlsx).  See the verification guide for every option.
"""
from __future__ import print_function

import argparse
import csv
import datetime
import fnmatch
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                       # usb_pl/
DEFAULT_CONFIG = os.path.join(ROOT, "config", "regression_tests.csv")
DEFAULT_FILELIST = os.path.join(ROOT, "filelist", "usb_pl.f")

# Full path of xrun on your server (output of:  which xrun).  Leave "xrun" if it is on the PATH.
#XRUN_PATH = "xrun"
XRUN_PATH = "/tools/eda/cadence/XCELIUM2009/tools/bin/xrun"
SPEEDS = ("ls", "fs", "hs")
CSV_COLUMNS = ["cfg", "plan_sl", "group", "test", "enable", "speeds", "seeds",
               "plusargs", "defparams", "tags", "timeout_s", "expect",
               "description"]

# regexes for the log
RE_SUMMARY = re.compile(r"^\s*UVM_(INFO|WARNING|ERROR|FATAL)\s*:\s*(\d+)\s*$")
RE_MSG_ID = re.compile(r"^UVM_(ERROR|FATAL)\b.*?\[([A-Za-z0-9_]+)\]")
RE_TOOL_ERR = re.compile(r"\*E,[A-Z0-9]+")


# --------------------------------------------------------------------------
# configuration file
# --------------------------------------------------------------------------
def load_config(path):
    """Return a list of dict rows.  Lines starting with '#' and blank lines are skipped."""
    rows = []
    with open(path, "r", newline="", encoding="utf-8") as fh:
        lines = [ln for ln in fh if ln.strip() and not ln.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    missing = [c for c in ("test", "speeds") if c not in (reader.fieldnames or [])]
    if missing:
        sys.exit("ERROR: %s has no column(s): %s" % (path, ", ".join(missing)))
    seen = set()
    for n, r in enumerate(reader, 2):
        r = dict((k.strip(), (v or "").strip()) for k, v in r.items() if k)
        if not r.get("test"):
            continue
        r.setdefault("cfg", "")
        r["cfg"] = r["cfg"] or "default"
        key = (r["test"], r["cfg"])
        if key in seen:
            sys.exit("ERROR: %s: duplicate test/cfg pair %s/%s" % (path, key[0], key[1]))
        seen.add(key)
        r["enable"] = r.get("enable", "1") not in ("0", "no", "n", "false", "")
        r["speeds"] = [s for s in r.get("speeds", "").lower().replace(",", " ").split() if s]
        for s in r["speeds"]:
            if s not in SPEEDS:
                sys.exit("ERROR: %s: row %d (%s): unknown speed '%s'" % (path, n, r["test"], s))
        r["seeds"] = int(r.get("seeds") or 1)
        r["tags"] = [t for t in r.get("tags", "").lower().replace(",", " ").split() if t]
        r["timeout_s"] = int(r.get("timeout_s") or 0)
        r["expect"] = r.get("expect") or "pass"
        rows.append(r)
    return rows


def sanitize(text):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", text)


# --------------------------------------------------------------------------
# job selection and expansion
# --------------------------------------------------------------------------
def match_any(name, patterns):
    return any(fnmatch.fnmatchcase(name, p) for p in patterns)


def split_list(value):
    return [x for x in re.split(r"[,\s]+", value or "") if x]


def select_rows(rows, args):
    out = []
    tests = split_list(args.tests)
    excl = split_list(args.exclude)
    groups = [g.lower() for g in split_list(args.group)]
    tags = [t.lower() for t in split_list(args.tags)]
    cfgs = split_list(args.cfg)
    sls = set(split_list(args.plan_sl))
    for r in rows:
        if not r["enable"] and not args.include_disabled:
            continue
        if tests and not match_any(r["test"], tests):
            continue
        if excl and match_any(r["test"], excl):
            continue
        if groups and r["group"].lower() not in groups:
            continue
        if tags and not (set(tags) & set(r["tags"])):
            continue
        if cfgs and not match_any(r["cfg"], cfgs):
            continue
        if sls and r["plan_sl"] not in sls:
            continue
        # with no selector at all, only run when --all is given
        if not (tests or groups or tags or cfgs or sls or args.all_rows or args.include_disabled):
            continue
        out.append(r)
    return out


def expand_jobs(rows, args):
    jobs = []
    speed_filter = [s.lower() for s in split_list(args.speed)]
    for r in rows:
        speeds = r["speeds"]
        if speed_filter:
            speeds = [s for s in speeds if s in speed_filter]
        nseeds = args.seeds if args.seeds else r["seeds"]
        for sp in speeds:
            for k in range(nseeds):
                seed = args.seed_base + k
                name = "%s__%s__%s__s%d" % (sanitize(r["test"]), sanitize(r["cfg"]), sp, seed)
                jobs.append({
                    "name": name, "test": r["test"], "cfg": r["cfg"], "speed": sp,
                    "seed": seed, "plan_sl": r["plan_sl"], "group": r["group"],
                    "plusargs": r["plusargs"], "defparams": r.get("defparams", ""),
                    "timeout_s": r["timeout_s"] or args.timeout,
                    "expect": r["expect"], "tags": r["tags"],
                    "status": "NOT_RUN", "reason": "", "secs": 0.0,
                })
    return jobs


# --------------------------------------------------------------------------
# command lines
# --------------------------------------------------------------------------
def base_flags(args):
    flags = ["-access", "+rwc", "-sv", "-uvm", "-f", os.path.abspath(args.filelist),
             "-timescale", "1ns/1ps", "-uvmhome", "CDNS-1.1d"]
    if args.top:
        flags += ["-top", args.top]
    if args.licqueue:
        flags += ["-licqueue"]
    flags += shlex.split(args.xrun_args or "")
    return flags


def coverage_flags(args, covtest=None):
    flags = ["-coverage", args.cov_types, "-covoverwrite",
             "-covworkdir", os.path.abspath(args.cov_dir), "-covscope", args.cov_scope]
    if args.cov_dut:
        flags += ["-covdut", args.cov_dut]
    if args.cov_file:
        flags += ["-covfile", os.path.abspath(args.cov_file)]
    if covtest:
        flags += ["-covtest", covtest]
    return flags


def build_cmd(job, args, rundir, compile_once_ok):
    """Command list for one job."""
    run_flags = ["+UVM_TESTNAME=" + job["test"],
                 "+UVM_VERBOSITY=" + args.verbosity,
                 "+SPEED=" + job["speed"],
                 "-svseed", str(job["seed"])]
    run_flags += shlex.split(args.plusargs or "")
    run_flags += shlex.split(job["plusargs"])
    log = os.path.join(rundir, "run.log")
    covtest = sanitize(job["name"])
    if compile_once_ok and not job["defparams"]:
        cmd = [args.xrun, "-R", "-snapshot", "usb_pl_snap",
               "-xmlibdirname", os.path.abspath(os.path.join(args.outdir, "xm_lib")),
               "-l", log, "-nocopyright"]
        if args.cov:
            cmd += ["-covtest", covtest, "-covworkdir", os.path.abspath(args.cov_dir),
                    "-covscope", args.cov_scope, "-covoverwrite"]
        return cmd + run_flags
    cmd = [args.xrun] + base_flags(args)
    cmd += ["-xmlibdirname", os.path.join(os.path.abspath(rundir), "xcelium.d"),
            "-l", log, "-nocopyright"]
    for d in shlex.split(job["defparams"]):
        cmd += ["-defparam", d] if not d.startswith("-defparam") else [d]
    if args.cov:
        cmd += coverage_flags(args, covtest)
    return cmd + run_flags


def build_compile_cmd(args):
    cmd = [args.xrun, "-elaborate", "-snapshot", "usb_pl_snap",
           "-xmlibdirname", os.path.abspath(os.path.join(args.outdir, "xm_lib")),
           "-l", os.path.join(args.outdir, "compile.log"), "-nocopyright"]
    cmd += base_flags(args)
    if args.cov:
        cmd += coverage_flags(args)
    return cmd


# --------------------------------------------------------------------------
# running and judging a job
# --------------------------------------------------------------------------
def judge(job, log_path, rc, timed_out, strict):
    """Set job['status'] and job['reason'] from the log."""
    counts = {}
    ids = {}
    tool_err = None
    summary_seen = False
    if os.path.exists(log_path):
        with open(log_path, "r", errors="replace", encoding="utf-8") as fh:
            for ln in fh:
                m = RE_SUMMARY.match(ln)
                if m:
                    counts[m.group(1)] = int(m.group(2))
                    summary_seen = True
                    continue
                m = RE_MSG_ID.match(ln)
                if m:
                    ids[m.group(2)] = ids.get(m.group(2), 0) + 1
                    continue
                if tool_err is None and RE_TOOL_ERR.search(ln):
                    tool_err = ln.strip()[:160]
    nerr = counts.get("ERROR", 0) + counts.get("FATAL", 0)
    nwarn = counts.get("WARNING", 0)
    top_ids = ", ".join("%s x%d" % kv for kv in sorted(ids.items(), key=lambda kv: -kv[1])[:5])
    job["uvm_errors"] = nerr
    job["uvm_warnings"] = nwarn
    job["error_ids"] = top_ids

    exp = job["expect"]
    if timed_out:
        job["status"], job["reason"] = "TIMEOUT", "no end after %d s" % job["timeout_s"]
        return
    if not summary_seen:
        job["status"] = "ERROR"
        job["reason"] = tool_err or ("no UVM report summary (xrun exit code %s)" % rc)
        return
    if exp.lower().startswith("fail"):
        # expected-fail run: pass only when the named rule fires
        pattern = exp.split(":", 1)[1] if ":" in exp else ""
        if nerr and (not pattern or re.search(pattern, " ".join(ids.keys()))):
            job["status"], job["reason"] = "PASS", "expected failure seen (%s)" % (top_ids or pattern)
        else:
            job["status"] = "FAIL"
            job["reason"] = "expected error '%s' did not occur" % pattern
        return
    if nerr:
        job["status"] = "FAIL"
        job["reason"] = "UVM_ERROR/FATAL %d: %s" % (nerr, top_ids)
    elif strict and nwarn:
        job["status"], job["reason"] = "FAIL", "%d UVM_WARNING (--strict)" % nwarn
    elif rc not in (0, None) and tool_err:
        job["status"], job["reason"] = "ERROR", tool_err
    else:
        job["status"], job["reason"] = "PASS", ""


def kill_group(proc):
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        time.sleep(2)
        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
    except (OSError, ProcessLookupError):
        pass


class Runner(object):
    def __init__(self, args, jobs, compile_once_ok):
        self.args = args
        self.jobs = jobs
        self.compile_once_ok = compile_once_ok
        self.lock = threading.Lock()
        self.done = 0
        self.stop = False
        self.procs = set()

    def run_one(self, job):
        args = self.args
        if self.stop:
            job["status"], job["reason"] = "SKIPPED", "interrupted"
            return
        rundir = os.path.join(args.outdir, "runs", job["name"])
        if not os.path.isdir(rundir):
            os.makedirs(rundir)
        cmd = build_cmd(job, args, rundir, self.compile_once_ok)
        job["cmd"] = " ".join(shlex.quote(c) for c in cmd)
        with open(os.path.join(rundir, "cmd.txt"), "w", encoding="utf-8") as fh:
            fh.write(job["cmd"] + "\n")
        log = os.path.join(rundir, "run.log")
        t0 = time.time()
        timed_out = False
        rc = None
        try:
            with open(os.path.join(rundir, "stdout.txt"), "w") as out:
                proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                        start_new_session=True)
                with self.lock:
                    self.procs.add(proc)
                tmo = job["timeout_s"] or None
                try:
                    rc = proc.wait(timeout=tmo)
                except subprocess.TimeoutExpired:
                    timed_out = True
                    kill_group(proc)
                    proc.wait()
                with self.lock:
                    self.procs.discard(proc)
        except OSError as exc:
            job["status"], job["reason"] = "ERROR", "cannot start '%s': %s" % (cmd[0], exc)
            job["secs"] = 0.0
            self.report(job)
            return
        job["secs"] = round(time.time() - t0, 1)
        if not os.path.exists(log):                       # simulator did not write -l file
            log = os.path.join(rundir, "stdout.txt")
        judge(job, log, rc, timed_out, args.strict)
        # clean up
        xd = os.path.join(rundir, "xcelium.d")
        if os.path.isdir(xd) and not args.keep_work:
            subprocess.call(["rm", "-rf", xd])
        if job["status"] == "PASS" and not args.keep_pass_logs:
            for f in ("stdout.txt",):
                p = os.path.join(rundir, f)
                if os.path.exists(p) and os.path.exists(os.path.join(rundir, "run.log")):
                    os.remove(p)
        self.report(job)

    def report(self, job):
        with self.lock:
            self.done += 1
            tail = (" -- " + job["reason"]) if job["reason"] and job["status"] != "PASS" else ""
            print("[%*d/%d] %-7s %-44s %s seed=%d (%.1fs)%s" % (
                len(str(len(self.jobs))), self.done, len(self.jobs), job["status"],
                job["test"] + ("" if job["cfg"] == "default" else "@" + job["cfg"]),
                job["speed"], job["seed"], job["secs"], tail))
            sys.stdout.flush()

    def run_all(self):
        with ThreadPoolExecutor(max_workers=max(1, self.args.jobs)) as ex:
            try:
                futs = [ex.submit(self.run_one, j) for j in self.jobs]
                for f in futs:
                    f.result()
            except KeyboardInterrupt:
                print("\nInterrupted: stopping running simulations ...")
                self.stop = True
                with self.lock:
                    for p in list(self.procs):
                        kill_group(p)
                for f in futs:
                    f.cancel()


# --------------------------------------------------------------------------
# reports
# --------------------------------------------------------------------------
def write_reports(jobs, args, elapsed):
    out = args.outdir
    tot = len(jobs)
    cnt = {}
    for j in jobs:
        cnt[j["status"]] = cnt.get(j["status"], 0) + 1

    # summary.csv
    cols = ["status", "test", "cfg", "speed", "seed", "plan_sl", "group", "secs",
            "uvm_errors", "uvm_warnings", "error_ids", "reason", "cmd"]
    with open(os.path.join(out, "summary.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(cols)
        for j in jobs:
            w.writerow([j.get(c, "") for c in cols])

    # per plan row: Sl num -> Pass / Fail (for pasting into the 'Run status' column)
    plan = {}
    for j in jobs:
        if not j["plan_sl"]:
            continue
        p = plan.setdefault(j["plan_sl"], {"test": j["test"], "pass": 0, "bad": 0, "n": 0})
        p["n"] += 1
        if j["status"] == "PASS":
            p["pass"] += 1
        else:
            p["bad"] += 1
    with open(os.path.join(out, "results_by_plan.csv"), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["Sl num", "Testname", "Run status", "jobs", "passed"])
        for sl in sorted(plan, key=lambda s: int(s) if s.isdigit() else 10 ** 6):
            p = plan[sl]
            w.writerow([sl, p["test"], "Pass" if p["bad"] == 0 else "Fail", p["n"], p["pass"]])

    # summary.txt
    lines = []
    lines.append("usb_pl regression  %s" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    lines.append("jobs: %d   %s   time: %.0f s" % (
        tot, "  ".join("%s=%d" % kv for kv in sorted(cnt.items())), elapsed))
    lines.append("")
    bad = [j for j in jobs if j["status"] != "PASS"]
    if bad:
        lines.append("Not passing:")
        for j in bad:
            lines.append("  %-8s %s@%s %s seed=%d  %s" % (j["status"], j["test"], j["cfg"],
                                                       j["speed"], j["seed"], j["reason"]))
        lines.append("")
    # per-test matrix
    lines.append("%-46s %-8s %-8s %-8s" % ("test@cfg", "ls", "fs", "hs"))
    matrix = {}
    for j in jobs:
        key = j["test"] + ("" if j["cfg"] == "default" else "@" + j["cfg"])
        cell = matrix.setdefault(key, {})
        cur = cell.get(j["speed"], "PASS")
        cell[j["speed"]] = j["status"] if (cur == "PASS" or j["status"] != "PASS") else cur
    for key in sorted(matrix):
        cells = ["%-8s" % matrix[key].get(s, "-") for s in SPEEDS]
        lines.append("%-46s %s" % (key, " ".join(cells)))
    text = "\n".join(lines) + "\n"
    with open(os.path.join(out, "summary.txt"), "w", encoding="utf-8") as fh:
        fh.write(text)

    # junit.xml
    def esc(s):
        return (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
                 .replace('"', "&quot;"))
    with open(os.path.join(out, "junit.xml"), "w", encoding="utf-8") as fh:
        fh.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        fh.write('<testsuite name="usb_pl" tests="%d" failures="%d" time="%.1f">\n' % (
            tot, len(bad), elapsed))
        for j in jobs:
            fh.write('  <testcase classname="%s" name="%s" time="%.1f">' % (
                esc(j["group"] or "usb_pl"), esc(j["name"]), j["secs"]))
            if j["status"] != "PASS":
                fh.write('<failure message="%s: %s"/>' % (esc(j["status"]), esc(j["reason"])))
            fh.write("</testcase>\n")
        fh.write("</testsuite>\n")

    # jobs.json (used by --rerun-failed)
    with open(os.path.join(out, "jobs.json"), "w", encoding="utf-8") as fh:
        json.dump(jobs, fh, indent=1)
    return text


def update_xlsx(path, plan_csv, dest):
    try:
        import openpyxl
    except ImportError:
        print("openpyxl is not installed: skipping --update-xlsx (results_by_plan.csv has the data)")
        return
    status = {}
    with open(plan_csv, newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            status[r["Sl num"]] = r["Run status"]
    wb = openpyxl.load_workbook(path)
    ws = wb["Control_Interrupt_Plan"]
    hdr = [c.value for c in ws[1]]
    col = hdr.index("Run status") + 1
    n = 0
    for row in ws.iter_rows(min_row=2):
        sl = str(row[0].value) if row[0].value is not None else ""
        if sl in status:
            ws.cell(row=row[0].row, column=col).value = status[sl]
            n += 1
    wb.save(dest)
    print("Run status of %d plan rows written to %s" % (n, dest))


# --------------------------------------------------------------------------
# coverage merge
# --------------------------------------------------------------------------
def merge_coverage(args):
    cov = os.path.abspath(args.cov_dir)
    scope = os.path.join(cov, args.cov_scope)
    if not os.path.isdir(scope):
        print("coverage: no data found in %s" % scope)
        return
    merged = os.path.join(os.path.abspath(args.outdir), "cov_merged")
    report = os.path.join(os.path.abspath(args.outdir), "cov_report")
    tcl = os.path.join(args.outdir, "cov_merge.tcl")
    with open(tcl, "w", encoding="utf-8") as fh:
        fh.write("# generated by run_regression.py -- run:  imc -exec %s\n" % tcl)
        fh.write("merge %s/* -overwrite -out %s\n" % (scope, merged))
        fh.write("load -run %s\n" % merged)
        fh.write("report -summary -metrics all -text -out %s/summary.txt -overwrite\n" % report)
        fh.write("report -html -metrics all -detail -out %s -overwrite\n" % report)
        fh.write("exit\n")
    if args.no_cov_merge:
        print("coverage: merge script written to %s (not run)" % tcl)
        return
    os.makedirs(report, exist_ok=True)
    cmd = [args.imc, "-exec", tcl]      # -batch and -exec exclude each other in imc
    print("coverage: " + " ".join(cmd))
    try:
        rc = subprocess.call(cmd, stdout=open(os.path.join(args.outdir, "cov_merge.log"), "w"),
                             stderr=subprocess.STDOUT)
    except OSError as exc:
        print("coverage: cannot run '%s' (%s). Run it by hand:  imc -exec %s" % (args.imc, exc, tcl))
        return
    if rc != 0:
        print("coverage: imc returned %d, see %s/cov_merge.log (script: %s)" % (rc, args.outdir, tcl))
    else:
        print("coverage: merged database %s, report %s/index.html" % (merged, report))


# --------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------
def parse_args(argv):
    p = argparse.ArgumentParser(
        description="usb_pl regression runner (run it from the sim/ directory).",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    g = p.add_argument_group("what to run (give at least one selector, or --all)")
    g.add_argument("--config", default=DEFAULT_CONFIG, help="test/configuration list (CSV)")
    g.add_argument("--all", dest="all_rows", action="store_true",
                   help="every enabled row of the config file")
    g.add_argument("--tags", default="", help="rows with any of these tags (comma list), e.g. smoke,negative")
    g.add_argument("--tests", default="", help="test names or globs (comma list), e.g. 'ctrl_*,intr_in_basic_test'")
    g.add_argument("--exclude", default="", help="test names or globs to leave out")
    g.add_argument("--group", default="", help="Control, Interrupt, Base (comma list)")
    g.add_argument("--cfg", default="", help="configuration labels or globs, e.g. default,gap_*")
    g.add_argument("--plan-sl", default="", help="Sl num of the plan rows (comma list)")
    g.add_argument("--speed", default="", help="restrict to ls, fs and/or hs")
    g.add_argument("--include-disabled", action="store_true", help="also run rows with enable=0")
    g.add_argument("--seeds", type=int, default=0, help="seeds per job (0 = value from the config file)")
    g.add_argument("--seed-base", type=int, default=1, help="first seed; seed k is base+k")
    g.add_argument("--rerun-failed", metavar="OUTDIR", default="",
                   help="re-run only the jobs that did not pass in an earlier regression directory")
    r = p.add_argument_group("running")
    r.add_argument("--jobs", "-j", type=int, default=1, help="simulations in parallel")
    r.add_argument("--timeout", type=int, default=1800, help="seconds per simulation (a row can override)")
    r.add_argument("--outdir", default="", help="output directory (default regress_<date>_<time>)")
    r.add_argument("--filelist", default=DEFAULT_FILELIST)
    r.add_argument("--xrun", default=XRUN_PATH, help="simulator command")
    r.add_argument("--top", default="", help="add -top <module> to xrun")
    r.add_argument("--verbosity", default="UVM_MEDIUM", help="+UVM_VERBOSITY value")
    r.add_argument("--plusargs", default="", help="extra plusargs for every run, e.g. '+SB_VERBOSE=1'")
    r.add_argument("--xrun-args", default="", help="extra xrun options for every run, quoted")
    r.add_argument("--no-licqueue", dest="licqueue", action="store_false",
                   help="do not pass -licqueue to xrun")
    r.add_argument("--compile-once", action="store_true",
                   help="elaborate once (xrun -elaborate) and run each job with xrun -R; rows with defparams still compile alone")
    r.add_argument("--strict", action="store_true", help="a UVM_WARNING also fails the run")
    r.add_argument("--keep-work", action="store_true", help="keep each run's xcelium.d directory")
    r.add_argument("--keep-pass-logs", action="store_true", help="keep stdout.txt of passing runs")
    r.add_argument("--list", action="store_true", help="print the selected jobs and stop")
    r.add_argument("--dry-run", action="store_true", help="print the xrun command of every job and stop")
    c = p.add_argument_group("code coverage (Xcelium + IMC)")
    c.add_argument("--cov", action="store_true", help="collect code coverage in every run")
    c.add_argument("--cov-types", default="B:E:F:T",
                   help="-coverage argument: B block, E expression, F fsm, T toggle; 'all' also adds functional")
    c.add_argument("--cov-dut", default="protocol_layer_top", help="-covdut module (empty = whole design)")
    c.add_argument("--cov-dir", default="", help="coverage work directory (default <outdir>/cov_work)")
    c.add_argument("--cov-scope", default="regress", help="-covscope name")
    c.add_argument("--cov-file", default="", help="optional -covfile (exclusions / scope control)")
    c.add_argument("--no-cov-merge", action="store_true", help="write the imc merge script but do not run it")
    c.add_argument("--imc", default="imc", help="coverage viewer command")
    x = p.add_argument_group("plan workbook")
    x.add_argument("--update-xlsx", default="", metavar="PLAN.xlsx",
                   help="write Pass/Fail into the Run status column of a copy of the test plan (needs openpyxl)")
    args = p.parse_args(argv)
    if not args.outdir:
        args.outdir = "regress_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    if not args.cov_dir:
        args.cov_dir = os.path.join(args.outdir, "cov_work")
    return args


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    if sys.version_info < (3, 6):
        sys.exit("Python 3.6 or newer is needed")
    if not os.path.exists(args.config):
        sys.exit("ERROR: config file not found: %s" % args.config)

    rows = load_config(args.config)
    if args.rerun_failed:
        with open(os.path.join(args.rerun_failed, "jobs.json"), encoding="utf-8") as fh:
            old = json.load(fh)
        jobs = []
        for j in old:
            if j["status"] != "PASS":
                j.update({"status": "NOT_RUN", "reason": "", "secs": 0.0})
                jobs.append(j)
        for j in jobs:
            j["timeout_s"] = j.get("timeout_s") or args.timeout
    else:
        sel = select_rows(rows, args)
        if not sel:
            print("Nothing selected. Give --all, --tags, --tests, --group, --cfg or --plan-sl.\n"
                  "Examples:  --tags smoke   --all   --tests 'ctrl_*' --speed fs")
            return 2
        jobs = expand_jobs(sel, args)
    if not jobs:
        print("No jobs after filtering.")
        return 2

    if args.list or args.dry_run:
        for j in jobs:
            if args.dry_run:
                rd = os.path.join(args.outdir, "runs", j["name"])
                print(" ".join(shlex.quote(c) for c in build_cmd(j, args, rd, args.compile_once)))
            else:
                print("%-44s %-14s %s seed=%d  %s" % (j["test"], j["cfg"], j["speed"], j["seed"],
                                                      j["plusargs"]))
        print("%d jobs" % len(jobs))
        return 0

    if not os.path.exists(args.filelist):
        sys.exit("ERROR: file list not found: %s" % args.filelist)
    if not os.path.isdir(args.outdir):
        os.makedirs(args.outdir)
    print("regression: %d jobs, %d in parallel, output %s%s" % (
        len(jobs), args.jobs, args.outdir, ", coverage on" if args.cov else ""))

    if args.compile_once:
        print("compile: " + " ".join(build_compile_cmd(args)))
        rc = subprocess.call(build_compile_cmd(args))
        if rc != 0:
            print("ERROR: elaboration failed, see %s/compile.log" % args.outdir)
            return 1

    t0 = time.time()
    runner = Runner(args, jobs, args.compile_once)
    runner.run_all()
    elapsed = time.time() - t0

    text = write_reports(jobs, args, elapsed)
    print("")
    print(text)
    if args.cov:
        merge_coverage(args)
    if args.update_xlsx:
        dest = os.path.join(args.outdir, os.path.basename(args.update_xlsx).replace(".xlsx", "_results.xlsx"))
        update_xlsx(args.update_xlsx, os.path.join(args.outdir, "results_by_plan.csv"), dest)
    print("reports: %s/{summary.txt,summary.csv,results_by_plan.csv,junit.xml,jobs.json}" % args.outdir)
    return 0 if all(j["status"] == "PASS" for j in jobs) else 1


if __name__ == "__main__":
    sys.exit(main())
