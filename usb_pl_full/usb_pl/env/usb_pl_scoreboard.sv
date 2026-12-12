`uvm_analysis_imp_decl(_sb_phy)
`uvm_analysis_imp_decl(_sb_ep)

class usb_pl_scoreboard extends uvm_scoreboard;

    `uvm_component_utils(usb_pl_scoreboard)

    uvm_analysis_imp_sb_phy #(phy_tx, usb_pl_scoreboard) phy_imp;
    phy_tx       phy_q[$];
    int unsigned phy_count;

    uvm_analysis_imp_sb_ep #(ep_tx, usb_pl_scoreboard) ep_imp;
    ep_tx       ep_q[$];
    int unsigned ep_count;

    function new(string name = "usb_pl_scoreboard", uvm_component parent);
        super.new(name, parent);
        phy_imp = new("phy_imp", this);
        ep_imp = new("ep_imp", this);
    endfunction

    virtual function void write_sb_phy(phy_tx t);
        phy_count++;
        phy_q.push_back(t);   // TODO: replace with checking against expected data
        //`uvm_info(get_type_name(), {"phy received: ", t.convert2string()}, UVM_HIGH)
    endfunction

    virtual function void write_sb_ep(ep_tx t);
        ep_count++;
        ep_q.push_back(t);   // TODO: replace with checking against expected data
        //`uvm_info(get_type_name(), {"ep received: ", t.convert2string()}, UVM_HIGH)
    endfunction

    virtual function void check_phase(uvm_phase phase);
        super.check_phase(phase);
        // TODO: report unmatched / leftover entries
    endfunction

    virtual function void report_phase(uvm_phase phase);
        super.report_phase(phase);
       // `uvm_info(get_type_name(), $sformatf("phy: %0d transactions", phy_count), UVM_LOW)
       // `uvm_info(get_type_name(), $sformatf("ep: %0d transactions", ep_count), UVM_LOW)
    endfunction

endclass
