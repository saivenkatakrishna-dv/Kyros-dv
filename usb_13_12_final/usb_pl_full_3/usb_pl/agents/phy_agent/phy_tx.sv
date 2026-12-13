
class phy_tx extends uvm_sequence_item;

    //==========================================================
    // PHY RECEIVE SIGNALS (HOST -> DEVICE DUT)
    //==========================================================

    rand bit       rx_active;
    rand bit       rx_sop;
    rand bit       rx_eop;
    rand bit [7:0] rx_byte;
    rand bit       rx_byte_valid;

    //==========================================================
    // PHY ERROR INJECTION SIGNALS
    //==========================================================

    rand bit       rx_stuff_error;
    rand bit       rx_sync_error;
    rand bit       rx_align_error;
    rand bit       rx_line_error;

    // DUT -> PHY side flag observed by phy_monitor (not driven by the BFM)
    bit            force_bitstuff_err;


    //==========================================================
    // FACTORY REGISTRATION
    //==========================================================

    `uvm_object_utils_begin(phy_tx)

        `uvm_field_int(rx_active,      UVM_ALL_ON)
        `uvm_field_int(rx_sop,         UVM_ALL_ON)
        `uvm_field_int(rx_eop,         UVM_ALL_ON)
        `uvm_field_int(rx_byte,        UVM_ALL_ON)
        `uvm_field_int(rx_byte_valid,  UVM_ALL_ON)

        `uvm_field_int(rx_stuff_error, UVM_ALL_ON)
        `uvm_field_int(rx_sync_error,  UVM_ALL_ON)
        `uvm_field_int(rx_align_error, UVM_ALL_ON)
        `uvm_field_int(rx_line_error,  UVM_ALL_ON)
        `uvm_field_int(force_bitstuff_err, UVM_ALL_ON)

    `uvm_object_utils_end


    //==========================================================
    // CONSTRUCTOR
    //==========================================================

    function new(string name = "phy_tx");
        super.new(name);
    endfunction


    //==========================================================
    // BASIC CONSTRAINTS
    //==========================================================

    constraint c_idle {

        if (!rx_active) {
            rx_byte_valid == 0;
            rx_sop        == 0;
            rx_eop        == 0;
        }

    }

    constraint c_error {

        !(rx_stuff_error ||
          rx_sync_error  ||
          rx_align_error ||
          rx_line_error) || rx_active;

    }


endclass

