module seven_segment_driver (
    input clk,
    input [31:0] data_in, // 8 số Hex (Mỗi số 4-bit)
    output reg [7:0] an,
    output reg [6:0] seg
);
    reg [19:0] refresh_counter;
    wire [2:0] led_activating_counter;

    always @(posedge clk) begin
        refresh_counter <= refresh_counter + 1;
    end
    assign led_activating_counter = refresh_counter[19:17];

    reg [4:0] hex_digit;
    always @(*) begin
        case(led_activating_counter)
            3'b000: begin an = 8'b11111110; hex_digit = data_in[3:0];   end
            3'b001: begin an = 8'b11111101; hex_digit = data_in[7:4];   end
            3'b010: begin an = 8'b11111011; hex_digit = data_in[11:8];  end
            3'b011: begin an = 8'b11110111; hex_digit = data_in[15:12]; end
            3'b100: begin an = 8'b11101111; hex_digit = data_in[19:16]; end
            3'b101: begin an = 8'b11011111; hex_digit = data_in[23:20]; end
            3'b110: begin an = 8'b10111111; hex_digit = data_in[27:24]; end
            3'b111: begin an = 8'b01111111; hex_digit = data_in[31:28]; end
        endcase
    end

    // Giải mã từ HEX sang LED 7 đoạn (Anode chung - Tích cực thấp)
    always @(*) begin
        case(hex_digit)
            4'h0: seg = 7'b0000001; 4'h1: seg = 7'b1001111;
            4'h2: seg = 4'b0010010; 4'h3: seg = 7'b0000110;
            4'h4: seg = 7'b1001100; 4'h5: seg = 7'b0100100;
            4'h6: seg = 7'b0100000; 4'h7: seg = 7'b0001111;
            4'h8: seg = 7'b0000000; 4'h9: seg = 7'b0000100;
            4'hA: seg = 7'b0001000; 4'hB: seg = 7'b1100000;
            4'hC: seg = 7'b0110001; 4'hD: seg = 7'b1000010;
            4'hE: seg = 7'b0110000; 4'hF: seg = 7'b0111000;
            default: seg = 7'b1111111;
        endcase
    end
endmodule