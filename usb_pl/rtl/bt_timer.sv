
module bt_timer #(
    parameter int COUNTER_WIDTH = 32
) (
    input  logic                    clk,
    input  logic                    rst_n,

    input  logic                    timer_clear,
    input  logic                    timer_enable,
    input  logic [COUNTER_WIDTH-1:0] timer_limit,

    output logic [COUNTER_WIDTH-1:0] elapsed_count,
    output logic                    threshold_reached
);

    // Free-running elapsed counter when enabled.
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            elapsed_count <= '0;

        else if (timer_clear)
            elapsed_count <= '0;

        else if (timer_enable && !threshold_reached)
            elapsed_count <= elapsed_count + 1'b1;
    end

    // Assert threshold when the programmed limit is reached.
    always_comb begin
        threshold_reached = (timer_limit != '0) && (elapsed_count >= timer_limit);
    end

endmodule

