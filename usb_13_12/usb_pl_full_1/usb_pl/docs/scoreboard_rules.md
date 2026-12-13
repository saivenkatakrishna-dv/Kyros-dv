# Device-side scoreboard – rule reference

`env/usb_pl_sb_core.sv` (checker) + `env/usb_pl_scoreboard.sv` (UVM wrapper).
It watches `protocol_layer_top` from the outside, every clock, on both interfaces, and reports
`UVM_ERROR <rule id>: [clk n] message` for every violation.  Section numbers are from the
USB 2.0 specification (usb_20.pdf); please verify them against the copy you work with.

## 1. What the scoreboard predicts

For every host packet the checker decodes the packet with its own CRC5/CRC16/PID code, works
out what a USB 2.0 device must do, and compares that with what the DUT does.

| Host packet | Condition | Legal DUT behaviour |
|---|---|---|
| any token / data, bad PID check field, bad CRC, wrong length, PHY error flag, no `rx_eop` | – | **silence** (8.2, 8.3.5, 8.4.x) |
| token for another address, or endpoint not set in `endpoint_enable` | – | **silence**; a DATA packet that follows OUT / SETUP is ignored too |
| SOF | – | **silence** (8.4.3) |
| DATA with no token, or arriving later than 16 bit times (LS/FS) after its token | – | **silence** |
| IN, non-iso | `endpoint_stalled` | **STALL** |
| IN, non-iso | `send_zlp` | **DATA(zero length)**, PID = current toggle |
| IN, non-iso | `endpoint_data_available` | **DATA** with the bytes supplied on `payload_in`, PID = current toggle, CRC16 correct |
| IN, non-iso | none of the above | **NAK** (a control endpoint may add its own status ZLP, knob `+SB_AUTO_ZLP`) |
| IN, isochronous | data / ZLP available | **DATA, never a handshake**; HS: DATA0 / DATA1,DATA0 / DATA2,DATA1,DATA0 by `transaction_per_frame`; halt ignored |
| IN, isochronous | nothing to send | **silence** |
| OUT, non-iso | packet larger than max packet size | **no ACK** (silence / NAK / STALL accepted) |
| OUT, non-iso | `endpoint_stalled` | **STALL** |
| OUT, non-iso | no `endpoint_space_available` and PID = expected toggle | **NAK** |
| OUT, non-iso | PID = expected toggle, space | **ACK**; HS bulk / control with `endpoint_nyet`: **NYET**; toggle advances; data forwarded on `payload_out` |
| OUT, non-iso | PID ≠ expected toggle | **ACK**, data discarded, toggle unchanged (8.6.4) |
| OUT, isochronous | – | **silence** (no handshake), data forwarded |
| SETUP | DATA0 with 8 bytes, control endpoint | **ACK** always (even if halted); both toggles set to DATA1; the 8 bytes appear on `setup_data` |
| SETUP | DATA1, other length, bad CRC | **silence** |
| PING (HS only) | `endpoint_stalled` / space / no space | **STALL / ACK / NAK**; below high speed: silence |
| host ACK after IN data | – | toggle advances, `in_transaction_ack_valid` pulses with the right `endpoint_address` |
| no host ACK after IN data | – | the **next IN returns the same PID and the same bytes** (8.6.3) |

Response time: the first `tx_byte` transfer must start inside the window below, counted in clocks from
the `rx_eop` cycle.  The windows are **computed from the USB 2.0 bit times and the protocol-layer clock**
(default 60 MHz = UTMI 8-bit; `+SB_CLK_MHZ=<f>` changes the clock and recomputes everything):

    clocks = bit_times x (bit period / clock period)      minimum rounded up, maximum rounded down
    bit period: LS 666.7 ns, FS 83.3 ns, HS 2.083 ns

| speed | spec limit (7.1.18) | 60 MHz | 100 MHz | 30 MHz |
|---|---|---|---|---|
| LS response | 2 .. 6.5 bit times | 80 .. 260 | 134 .. 433 | 40 .. 130 |
| FS response | 2 .. 6.5 bit times | 10 .. 32 | 17 .. 54 | 5 .. 16 |
| HS response | 8 .. 192 bit times | 1 .. 24 | 2 .. 40 | 1 .. 12 |
| host must not time out before (7.1.19) | LS/FS 16, HS 736 bit times | 640 / 80 / 92 | 1066 / 133 / 153 | 320 / 40 / 46 |
| host has timed out by | LS/FS 18, HS 816 bit times | 720 / 90 / 102 | 1200 / 150 / 170 | 360 / 45 / 51 |

The limits are those at the device connector (6.5 bit times for a detachable cable, 7.5 for a captive one).
The PHY adds latency between the wire and the interface, so the window seen by the protocol layer should be
the spec window minus the PHY's receive + transmit latency; if your PHY latency is known, tighten the
maximum with `+SB_TA_<LS|FS|HS>_MAX=n`.  The same windows must be used for the
`*_TURNAROUND_MIN/MAX` parameters of `protocol_layer_top` (set in `top/usb_pl_top.sv`).
Tolerance ±2 clocks (so a 1-clock HS minimum can never be flagged as early).
A response after the maximum but before the host's own timeout is `SB_RESP_LATE`; none at all is
`SB_RESP_MISSING`.

## 2. Rule IDs

### Response behaviour

| ID | Checks | Spec |
|---|---|---|
| SB_RESP_KIND | The handshake / DATA the DUT sent is not in the legal set above (e.g. NAK although data is available, ACK for an oversize packet, NYET below HS, STALL for SETUP) | 8.4.5, 8.5.1 – 8.5.4 |
| SB_RESP_UNEXPECTED | DUT transmitted although silence was required (bad CRC5/CRC16/PID, foreign address, disabled endpoint, SOF, isochronous OUT, PING below HS …) | 8.3.5, 8.4.3, 8.5.4 |
| SB_RESP_MISSING | No answer within the host timeout where one was required | 7.1.19, 8.5 |
| SB_RESP_EARLY / SB_RESP_LATE | Response starts before the minimum / after the maximum turnaround | 7.1.18, 7.1.19 |
| SB_HS_ONLY | NYET, PING-related answer or DATA2 used below high speed | 8.4.5, 8.5.1, 5.9 |
| SB_DATA_DIR | DATA packet sent by the DUT that is not an answer to an IN token | 8.5 |

### IN data packet content

| ID | Checks | Spec |
|---|---|---|
| SB_DATA_PID | DATA PID wrong for the toggle state (DATA1 after SETUP, toggle only moves after a good host ACK, reset by `endpoint_toggle_clr` / reset, HS isochronous DATA2/1/0 order, MDATA never) | 8.6.1, 8.6.2, 5.9 |
| SB_RETRY | After a missing / corrupted host ACK the retransmission must repeat PID **and** bytes | 8.6.3 |
| SB_DATA_PAYLOAD | Bytes on the wire differ from the bytes the endpoint supplied on `payload_in` / more or fewer bytes / data without any `payload_request` stream | 8.3.3 |
| SB_DATA_CRC16 | CRC16 wrong (verified with an independent implementation) | 8.3.5.2 |
| SB_DATA_LEN | Payload longer than the maximum packet size of the speed / transfer type (LS 8, FS 64, HS control 64 / bulk 512 / interrupt and isochronous 1024, FS isochronous 1023; override `+SB_MPS_IN_<ep>`) | 5.5.3, 5.6.3, 5.7.3, 5.8.3 |
| SB_DATA_ZLP | `send_zlp` set but data not zero length, or data available but a ZLP sent | 8.5 |
| SB_UNDERRUN | `endpoint_underrun`: the DUT must corrupt the packet (HS: bad CRC16, LS/FS: `force_bitstuff_err`) | interface rule |
| SB_FBE_SPURIOUS | `force_bitstuff_err` asserted without an underrun or outside a packet | interface rule |

### PHY transmit interface (`tx_byte_*`)

| ID | Checks |
|---|---|
| SB_TX_SOP / SB_TX_EOP | first byte needs `tx_byte_sop`, last byte `tx_byte_eop`; no sop inside a packet; no eop outside |
| SB_TX_GAP | `tx_byte_valid` must stay high from sop to eop (except on underrun) |
| SB_TX_STABLE | `tx_byte`, sop, eop, valid must not change while `tx_byte_ready` is low |
| SB_TX_HS_FRAME | a handshake is one byte carrying both sop and eop (8.3.4) |
| SB_TX_SHAPE | packet length fits its PID: handshake 1 byte, DATA ≥ 3 bytes |
| SB_TX_PID | DUT PID check field wrong, or a PID a device never sends (tokens, SOF, PING, MDATA) |
| SB_TX_COLLISION | DUT transmits while the host packet is still active (half duplex bus) |
| SB_RST_TX | `tx_byte_valid` high while `rst_n` is low |
| SB_X_TX | X / Z on `tx_byte*` or `force_bitstuff_err` after reset |

### Endpoint interface

| ID | Checks |
|---|---|
| SB_EP_REQ | `payload_request` without a pending IN token to an enabled endpoint |
| SB_EP_REQ_EARLY / SB_EP_REQ_STALL (warnings) | request before the token ended; request although halted / no data (not for isochronous) |
| SB_EP_ADDR | `endpoint_address` during the request is not the token's endpoint |
| SB_IN_STREAM | `payload_in` transferred (`valid && payload_ready`) without a request |
| SB_SETUP_DELIV | the 8 bytes + `endpoint_address` on `setup_data` differ from the ACKed SETUP packet; missing; or delivered without an accepted SETUP |
| SB_SETUP_FRAME | `setup_last` without `setup_valid`; not exactly 8 bytes |
| SB_OUT_DELIV | (off by default, `+SB_OUT_DELIVERY=1`) accepted OUT payload not delivered / delivered twice / delivered for a NAKed, duplicate or corrupted packet |
| SB_OUT_FRAME | `payload_out_last` without `payload_out_valid` |
| SB_ACKV | `in_transaction_ack_valid` missing after a host ACK, spurious, or for the wrong endpoint |
| SB_X_EP | X / Z on `payload_request`, `payload_ready`, `in_transaction_ack_valid`, `setup_valid`, `payload_out_valid` |
| SB_SPEED | `speed` = 2'b11 (reserved) |

### Stimulus self-check (finds testbench / PHY-model mistakes, not DUT bugs; `+SB_CHECK_STIM=0` turns them off)

| ID | Checks |
|---|---|
| SB_STIM_TAIL | `rx_active` must stay high one more clock after the `rx_eop` cycle |
| SB_STIM_SOP / SB_STIM_BYTE | no `rx_sop` / `rx_byte_valid` in that extra clock; packet must start with `rx_sop` |
| SB_STIM_EOP / SB_STIM_IDLE | `rx_eop` without packet; `rx_byte_valid` while `rx_active` low |

## 3. Assumptions you should confirm against the DUT specification

1. `payload_out_valid` delivery is not checked unless `+SB_OUT_DELIVERY=1` (known RTL issue).
2. `device_addr_valid` is ignored (`+SB_ADDR_VALID_MODE=1` makes "invalid" mean "only address 0").
3. A control endpoint may answer the status-stage IN with its own ZLP (`reg_send_zlp`); this is allowed by default.
4. Oversize OUT packets: the DUT document does not say whether the answer is silence, NAK or STALL; only ACK is an error.
5. Interrupt IN at HS with `transaction_per_frame` ≠ 0: DATA0/1/2 are all accepted.
6. NYET is only accepted for high-speed **bulk and control** OUT endpoints with `endpoint_nyet`.
7. Low-speed bulk / isochronous are outside the specification; those combinations are not checked.

## 4. Reading a failure

```
UVM_ERROR ... [SB_RESP_KIND] [clk 4121] DUT answered NAK but the legal answers are {ACK }
(OUT accepted -> ACK)  [ep1 FS INT]
```
The text names the rule, the clock (counted from time 0, one count per `clk`), what the DUT did,
the legal set with the reason in brackets, and the endpoint, speed and transfer type.
Run with `+SB_VERBOSE=1` to see every decoded packet (`HOST ...` / `DUT  ...`) around that clock.
At the end of the test the rule table lists how often every rule was checked and how often it failed;
a rule with 0 checks was never exercised by the tests that ran.
