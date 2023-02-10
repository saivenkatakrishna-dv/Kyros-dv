
module bt_top #(
    parameter int COUNTER_WIDTH = 32,

    parameter logic [1:0] SPEED_FS = 2'b00,
    parameter logic [1:0] SPEED_LS = 2'b01,
    parameter logic [1:0] SPEED_HS = 2'b10,

    parameter logic [1:0] TYPE_CONTROL     = 2'b00,
    parameter logic [1:0] TYPE_BULK        = 2'b01,
    parameter logic [1:0] TYPE_INTERRUPT  = 2'b10,
    parameter logic [1:0] TYPE_ISOCHRONOUS = 2'b11,

    parameter logic [COUNTER_WIDTH-1:0] LS_MIN = 80,
    parameter logic [COUNTER_WIDTH-1:0] LS_MAX = 260,

    parameter logic [COUNTER_WIDTH-1:0] FS_MIN = 10,
    parameter logic [COUNTER_WIDTH-1:0] FS_MAX = 32,

    parameter logic [COUNTER_WIDTH-1:0] HS_MIN = 1,
    parameter logic [COUNTER_WIDTH-1:0] HS_MAX = 24,

    parameter logic [COUNTER_WIDTH-1:0] LS_TIMEOUT = 680,
    parameter logic [COUNTER_WIDTH-1:0] FS_TIMEOUT = 85,
    parameter logic [COUNTER_WIDTH-1:0] HS_TIMEOUT = 102

) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic [1:0]  speed_cfg,
    input  logic [1:0]  transfer_type,

    input  logic        packet_valid,
    input  logic [3:0]  packet_pid,
    input  logic        packet_error,

    input  logic        phy_eop_ref,
    input  logic        phy_packet_start,
    input  logic        phy_sop_ref,
    input  logic        dev_eop_ref,

    output logic        bt_timeout_status,
    output logic        bt_timing_valid
);

    localparam logic [3:0] PID_OUT   = 4'b0001;
    localparam logic [3:0] PID_IN    = 4'b1001;
    localparam logic [3:0] PID_SETUP = 4'b1101;

    logic transaction_start;

    logic [COUNTER_WIDTH-1:0] response_min;
    logic [COUNTER_WIDTH-1:0] response_max;
    logic [COUNTER_WIDTH-1:0] response_timeout;

    logic [COUNTER_WIDTH-1:0] elapsed_count;
    logic [COUNTER_WIDTH-1:0] timer_limit;

    logic timer_clear;
    logic timer_enable;
    logic threshold_reached;

    // Detect valid IN, OUT and SETUP tokens.
    always_comb begin
        transaction_start = 1'b0;

        if (packet_valid) begin
            case (packet_pid)
                PID_IN,
                PID_OUT,
                PID_SETUP: transaction_start = 1'b1;

                default: transaction_start = 1'b0;
            endcase
        end
    end

    // Select timing values according to USB speed.
    always_comb begin
        response_min     = '0;
        response_max     = '0;
        response_timeout = '0;

        case (speed_cfg)

            SPEED_LS: begin
                response_min     = LS_MIN;
                response_max     = LS_MAX;
                response_timeout = LS_TIMEOUT;
            end

            SPEED_FS: begin
                response_min     = FS_MIN;
                response_max     = FS_MAX;
                response_timeout = FS_TIMEOUT;
            end

            SPEED_HS: begin
                response_min     = HS_MIN;
                response_max     = HS_MAX;
                response_timeout = HS_TIMEOUT;
            end

            default: begin
                response_min     = '0;
                response_max     = '0;
                response_timeout = '0;
            end

        endcase
    end

    bt_fsm_controller #(
        .COUNTER_WIDTH(COUNTER_WIDTH)
    ) u_bt_fsm_controller (
        .clk                 (clk),
        .rst_n               (rst_n),

        .transaction_start   (transaction_start),
        .packet_pid          (packet_pid),
        .transfer_type       (transfer_type),
        .packet_valid        (packet_valid),
        .packet_error        (packet_error),

        .phy_eop_ref         (phy_eop_ref),
        .phy_packet_start    (phy_packet_start),
        .phy_sop_ref         (phy_sop_ref),
        .dev_eop_ref         (dev_eop_ref),

        .response_min        (response_min),
        .response_max        (response_max),
        .response_timeout    (response_timeout),

        .elapsed_count       (elapsed_count),
        .threshold_reached   (threshold_reached),

        .timer_clear         (timer_clear),
        .timer_enable        (timer_enable),
        .timer_limit         (timer_limit),

        .bt_timeout_status   (bt_timeout_status),
        .bt_timing_valid     (bt_timing_valid)
    );

    bt_timer #(
        .COUNTER_WIDTH(COUNTER_WIDTH)
    ) u_bt_timer (
        .clk                 (clk),
        .rst_n               (rst_n),
        .timer_clear         (timer_clear),
        .timer_enable        (timer_enable),
        .timer_limit         (timer_limit),

        .elapsed_count       (elapsed_count),
        .threshold_reached   (threshold_reached)
    );

endmodule

