
module bt_fsm_controller #(
    parameter int COUNTER_WIDTH = 32
) (
    input  logic                    clk,
    input  logic                    rst_n,

    input  logic                    transaction_start,
    input  logic [3:0]              packet_pid,
    input  logic [1:0]              transfer_type,
    input  logic                    packet_valid,
    input  logic                    packet_error,

    input  logic                    phy_eop_ref,
    input  logic                    phy_packet_start,
    input  logic                    phy_sop_ref,
    input  logic                    dev_eop_ref,

    input  logic [COUNTER_WIDTH-1:0] response_min,
    input  logic [COUNTER_WIDTH-1:0] response_max,
    input  logic [COUNTER_WIDTH-1:0] response_timeout,

    input  logic [COUNTER_WIDTH-1:0] elapsed_count,
    input  logic                    threshold_reached,

    output logic                    timer_clear,
    output logic                    timer_enable,
    output logic [COUNTER_WIDTH-1:0] timer_limit,

    output logic                    bt_timeout_status,
    output logic                    bt_timing_valid
);

    localparam logic [3:0] PID_IN    = 4'b1001;
    localparam logic [3:0] PID_DATA0 = 4'b0011;
    localparam logic [3:0] PID_DATA1 = 4'b1011;
    localparam logic [3:0] PID_DATA2 = 4'b0111;
    localparam logic [3:0] PID_MDATA = 4'b1111;

    localparam logic [1:0] TRANSFER_ISOCHRONOUS = 2'b11;

    typedef enum logic [2:0] {
        IDLE,
        WAIT_HOST_DATA_EOP,
        MEASURE_DEVICE_RESPONSE,
        WAIT_DEVICE_DATA_EOP,
        MEASURE_HOST_RESPONSE
    } state_t;

    state_t state_reg;
    state_t state_next;

    logic [3:0] active_packet_pid;
    logic [3:0] current_packet_pid;

    logic [COUNTER_WIDTH-1:0] active_response_min;
    logic [COUNTER_WIDTH-1:0] active_response_max;
    logic [COUNTER_WIDTH-1:0] active_response_timeout;

    logic active_is_in;
    logic active_is_iso;
    logic device_data_seen;

    logic is_data_pid;
    logic first_eop_detected;
    logic device_sop_detected;
    logic device_data_eop_detected;
    logic host_sop_detected;

    // Use the live PID when packet_valid is high.
    // Otherwise use the last captured packet PID.
    always_comb begin
        current_packet_pid = packet_valid ? packet_pid : active_packet_pid;
    end

    // Identify USB DATA packet PIDs.
    always_comb begin
        is_data_pid = 1'b0;

        case (current_packet_pid)
            PID_DATA0,
            PID_DATA1,
            PID_DATA2,
            PID_MDATA: is_data_pid = 1'b1;

            default: is_data_pid = 1'b0;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            active_packet_pid      <= '0;
            active_response_min    <= '0;
            active_response_max    <= '0;
            active_response_timeout <= '0;

            active_is_in           <= 1'b0;
            active_is_iso          <= 1'b0;
            device_data_seen       <= 1'b0;
        end
        else begin

            if (packet_valid)
                active_packet_pid <= packet_pid;

            if (state_reg == IDLE && transaction_start) begin
                active_response_min     <= response_min;
                active_response_max     <= response_max;
                active_response_timeout <= response_timeout;

                active_is_in     <= (packet_pid == PID_IN);
                active_is_iso    <= (transfer_type == TRANSFER_ISOCHRONOUS);
                device_data_seen <= 1'b0;
            end

            // Record a DATA response during the IN response phase.
            if (active_is_in && state_reg == MEASURE_DEVICE_RESPONSE && packet_valid && is_data_pid)
                device_data_seen <= 1'b1;

            // Also handle DATA PID and device SOP occurring together.
            if (active_is_in && state_reg == MEASURE_DEVICE_RESPONSE && device_sop_detected && is_data_pid)
                device_data_seen <= 1'b1;

            if (state_reg == WAIT_DEVICE_DATA_EOP && packet_valid && is_data_pid)
                device_data_seen <= 1'b1;

            if (state_reg == IDLE && transaction_start)
                device_data_seen <= 1'b0;
        end
    end

    always_comb begin
        first_eop_detected = 1'b0;

        if (phy_eop_ref) begin
            if (active_is_in && current_packet_pid == PID_IN)
                first_eop_detected = 1'b1;

            else if (!active_is_in && is_data_pid)
                first_eop_detected = 1'b1;
        end
    end

    assign device_sop_detected = phy_packet_start;

    assign device_data_eop_detected = dev_eop_ref && (device_data_seen || (packet_valid && is_data_pid)) && is_data_pid;

    assign host_sop_detected = phy_sop_ref;

    // FSM next-state logic.
    always_comb begin
        state_next = state_reg;

        case (state_reg)

            IDLE: begin
                if (transaction_start) begin

                    // Isochronous OUT has no handshake response.
                    if (!(packet_pid != PID_IN && transfer_type == TRANSFER_ISOCHRONOUS))
                        state_next = WAIT_HOST_DATA_EOP;
                end
            end

            WAIT_HOST_DATA_EOP: begin
                if (packet_error)
                    state_next = IDLE;

                else if (first_eop_detected)
                    state_next = MEASURE_DEVICE_RESPONSE;
            end

            MEASURE_DEVICE_RESPONSE: begin
                if (packet_error)
                    state_next = IDLE;

                else if (device_sop_detected) begin
                    if (active_is_in && !active_is_iso) 
                        state_next = WAIT_DEVICE_DATA_EOP;
                    else
                        state_next = IDLE;
                end

                else if (threshold_reached)
                    state_next = IDLE;
            end

            WAIT_DEVICE_DATA_EOP: begin
                if (packet_error)
                    state_next = IDLE;

                else if (device_data_eop_detected)
                    state_next = MEASURE_HOST_RESPONSE;
            end

            MEASURE_HOST_RESPONSE: begin
                if (host_sop_detected || packet_error || threshold_reached)
                    state_next = IDLE;
            end

            default: state_next = IDLE;

        endcase
    end

    // Timer control.
    always_comb begin
        timer_clear  = 1'b0;
        timer_enable = 1'b0;
        timer_limit  = '0;

        case (state_reg)

            IDLE: begin
                if (transaction_start)
                    timer_clear = 1'b1;
            end

            WAIT_HOST_DATA_EOP: begin
                if (first_eop_detected || packet_error)
                    timer_clear = 1'b1;
            end

            MEASURE_DEVICE_RESPONSE: begin
                timer_limit = active_response_timeout;

                if (device_sop_detected || packet_error)
                    timer_clear = 1'b1;
                else
                    timer_enable = 1'b1;
            end

            WAIT_DEVICE_DATA_EOP: begin
                if (device_data_eop_detected || packet_error)
                    timer_clear = 1'b1;
            end

            MEASURE_HOST_RESPONSE: begin
                timer_limit = active_response_timeout;

                if (host_sop_detected || packet_error)
                    timer_clear = 1'b1;
                else
                    timer_enable = 1'b1;
            end

            default: begin
                timer_clear  = 1'b0;
                timer_enable = 1'b0;
                timer_limit  = '0;
            end

        endcase
    end

    // State register.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state_reg <= IDLE;
        else
            state_reg <= state_next;
    end

    // Timing result generation.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bt_timeout_status <= 1'b0;
            bt_timing_valid   <= 1'b0;
        end
        else begin
            bt_timeout_status <= 1'b0;
            bt_timing_valid   <= 1'b0;

            if (state_reg == MEASURE_DEVICE_RESPONSE && device_sop_detected) begin

                bt_timing_valid <= 1'b1;

                if (elapsed_count < active_response_min || elapsed_count > active_response_max)
                    bt_timeout_status <= 1'b1;
            end

            if (state_reg == MEASURE_DEVICE_RESPONSE && threshold_reached && !device_sop_detected) begin

                bt_timing_valid   <= 1'b1;
                bt_timeout_status <= 1'b1;
            end

            if (state_reg == MEASURE_HOST_RESPONSE && host_sop_detected) begin

                bt_timing_valid <= 1'b1;
            end

            if (state_reg == MEASURE_HOST_RESPONSE && threshold_reached && !host_sop_detected) begin

                bt_timing_valid   <= 1'b1;
                bt_timeout_status <= 1'b1;
            end
        end
    end

endmodule


