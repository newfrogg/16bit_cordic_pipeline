module top_nexys_cordic (
    input clk,                  // Chân E3 (100MHz)
    input btnCpuReset,          // Chân C12 (Nút đỏ Reset)
    input btnU,                 // Bấm để nạp X từ Switch
    input btnD,                 // Bấm để nạp Y từ Switch
    input btnC,                 // Bấm để bắt đầu tính CORDIC
    input [15:0] sw,            // 16 Switch trên board
    output [7:0] an,            // 8 chân điều khiển Anode LED 7 đoạn
    output [6:0] seg            // 7 chân đoạn Led CA->CG
);
    reg [15:0] x_reg, y_reg;
    wire [15:0] x_result, z_result;
    wire cordic_ready;
    
    // Tín hiệu reset tích cực cao cho mạch logic trong
    wire sys_rst = !btnCpuReset; 

    // Giao tiếp nhập (Input Input): Đọc trạng thái nút bấm để chốt dữ liệu
    always @(posedge clk) begin
        if (sys_rst) begin
            x_reg <= 16'h0064; // Giá trị mặc định ban đầu nếu không nhập
            y_reg <= 16'h0064;
        end else begin
            if (btnU) x_reg <= sw; // Gạt switch rồi ấn nút UP để nạp X
            if (btnD) y_reg <= sw; // Gạt switch rồi ấn nút DOWN để nạp Y
        end
    end

    // Gọi lõi CORDIC
    cordic_core u_cordic (
        .clk(clk),
        .rst(sys_rst),
        .start(btnC), // Ấn nút CENTER để kích hoạt tính toán
        .x_in(x_reg),
        .y_in(y_reg),
        .x_out(x_result),
        .z_out(z_result),
        .ready(cordic_ready)
    );

    reg [31:0] display_data;
    always @(posedge clk) begin
        if (sys_rst) begin
            display_data <= 32'h00000000;
        end else if (cordic_ready) begin
            // 4 số LED bên trái hiển thị Biên độ X, 4 số bên phải hiển thị Góc Z (độ*256)
            display_data <= {x_result, z_result}; 
        end
    end

    // Giao tiếp xuất (Output Interface): Đẩy dữ liệu ra LED 7 Thanh
    seven_segment_driver u_led (
        .clk(clk),
        .data_in(display_data),
        .an(an),
        .seg(seg)
    );
endmodule
