module cordic_core (
    input clk,
    input rst,
    input start,
    input [15:0] x_in,
    input [15:0] y_in,
    output reg [15:0] x_out, // Biên độ (đã nhân hệ số K)
    output reg [15:0] z_out, // Góc Theta (tính theo góc LUT)
    output reg ready
);
    // Bảng LUT góc arctan(2^-i) nhân với 256 để chuyển sang số nguyên
    // i = 0 đến 7
    wire [15:0] atan_lut [0:7];
    assign atan_lut[0] = 16'd11440; // atan(1) * 256 = 45 * 256
    assign atan_lut[1] = 16'd6756;  // atan(0.5) * 256 = 26.56 * 256
    assign atan_lut[2] = 16'd3572;  // atan(0.25) * 256 = 14.03 * 256
    assign atan_lut[3] = 16'd1814;  // ...
    assign atan_lut[4] = 16'd910;
    assign atan_lut[5] = 16'd455;
    assign atan_lut[6] = 16'd228;
    assign atan_lut[7] = 16'd114;

    reg signed [15:0] x, y, z;
    reg [3:0] i;
    reg [1:0] state;

    localparam IDLE = 2'b00, CALC = 2'b01, DONE = 2'b10;

    always @(posedge clk) begin
        if (rst) begin
            state <= IDLE;
            ready <= 1'b0;
        end else begin
            case (state)
                IDLE: begin
                    ready <= 1'b0;
                    if (start) begin
                        x <= x_in;
                        y <= y_in;
                        z <= 16'd0;
                        i <= 0;
                        state <= CALC;
                    end
                end
                CALC: begin
                    if (y[15] == 1'b0) begin // y >= 0 -> xoay ngược chiều kim ĐH
                        x <= x + (y >>> i);
                        y <= y - (x >>> i);
                        z <= z + atan_lut[i];
                    end else begin           // y < 0 -> xoay cùng chiều kim ĐH
                        x <= x - (y >>> i);
                        y <= y + (x >>> i);
                        z <= z - atan_lut[i];
                    end
                    
                    if (i == 7) begin
                        state <= DONE;
                    end else begin
                        i <= i + 1;
                    end
                end
                DONE: begin
                    x_out <= x; // Kết quả biên độ (chưa bù hệ số K = 0.607)
                    z_out <= z; // Kết quả góc Theta
                    ready <= 1'b1;
                    state <= IDLE;
                end
            endcase
        end
    end
endmodule