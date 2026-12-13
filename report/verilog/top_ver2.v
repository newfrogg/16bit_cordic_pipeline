module top_system (
    input wire clk,                 // Chân E3 (100MHz)
    input wire btnCpuReset,         // Nút Reset tích cực thấp (Nút đỏ)
    input wire [16:0] sw,           // 16 Switches vật lý trên board
    input wire btnU,                // Nút nhấn nạp X (hoặc Y tùy thiết kế của bạn)
    input wire btnD,                // Nút nhấn nạp Y
    input wire btnC,                // Nút Center kích hoạt tính toán thủ công
    input wire uart_rx,             // Chân nhận UART RX từ PC
    
    output wire [7:0] an,           // Điều khiển 8 Anode LED 7 thanh
    output wire [6:0] seg,          // Điều khiển Cathode LED 7 thanh
    output wire uart_tx             // Chân truyền UART TX lên PC
);

    // --- Lật trạng thái reset để đồng bộ hệ thống tích cực cao (nếu các sub-module dùng rst tích cực cao) ---
    wire rst_n = btnCpuReset;

    // --- Định nghĩa các đường dây liên kết hệ thống (Internal Wires) ---
    reg  [15:0] reg_X, reg_Y, reg_Z;
    wire [15:0] uart_data_rx;
    wire        uart_rx_fire;
    
    wire [15:0] cordic_sin_out;
    wire [15:0] cordic_cos_out;
    wire        cordic_ready;
    wire        cordic_start;
    
    wire        tx_busy;
    reg  [15:0] data_to_pc;
    reg         tx_start_reg;

    // --- 1. KHỐI CHỐT DỮ LIỆU NGÕ VÀO THỦ CÔNG (SWITCH / BUTTON) ---
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_X <= 16'h0000;
            reg_Y <= 16'h0000;
            reg_Z <= 16'h0000;
        end else begin
            if (btnU) reg_X <= sw; // Chốt dữ liệu X từ Switch
            if (btnD) reg_Y <= sw; // Chốt dữ liệu Y từ Switch
            
            // Nếu nhận góc qua UART thì nạp trực tiếp vào Z, ngược lại nếu nhấn nút Center thì lấy từ Switch
            if (uart_rx_fire) begin
                reg_Z <= uart_data_rx;
            end else if (btnC) begin
                reg_Z <= sw;
            end
        end
    end

    // Lệnh kích hoạt tính toán CORDIC: Nhấn nút Center HOẶC tự động kích hoạt khi PC truyền xong góc qua UART
    assign cordic_start = btnC | uart_rx_fire;

    // --- 2. KHỐI KẾT NỐI UART RX (NHẬN DỮ LIỆU TỪ PC) ---
    uart_rx_ascii_16bit u_uart_rx (
        .clk(clk),
        .rst_n(rst_n),
        .uart_rx(uart_rx),
        .data_out(uart_data_rx),
        .rx_done(uart_rx_fire)
    );

    // --- 3. BỘ TÍNH TOÁN CORDIC CORE (GIẢ ĐỊNH MODULE GỐC CỦA BẠN) ---
    // Module này nhận X, Y, Z đầu vào để tính toán Sin / Cos
    cordic_core u_cordic (
        .clk(clk),
        .rst(!rst_n), // Đổi cực nếu module CORDIC dùng reset tích cực cao
        .start(cordic_start),
        .x_in(reg_X),
        .y_in(reg_Y),
        .z_in(reg_Z),
        .sin_out(cordic_sin_out),
        .cos_out(cordic_cos_out),
        .ready(cordic_ready)
    );

    // --- 4. KHỐI KẾT NỐI UART TX ĐẨY KẾT QUẢ ASCII LÊN PC ---
    uart_tx_ascii_16bit u_uart_tx (
        .clk(clk),
        .rst_n(rst_n),
        .data_in(data_to_pc),
        .tx_start(tx_start_reg),
        .uart_tx(uart_tx),
        .tx_busy(tx_busy)
    );

    // FSM nhỏ để tự động đẩy tuần tự cả kết quả Sin rồi tới Cos lên PC khi tính xong
    reg [1:0] tx_fsm;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_fsm       <= 0;
            tx_start_reg <= 1'b0;
            data_to_pc   <= 16'h0000;
        end else begin
            tx_start_reg <= 1'b0;
            case (tx_fsm)
                0: begin
                    if (cordic_ready) begin // Khi CORDIC tính xong
                        data_to_pc   <= cordic_sin_out; // Chuẩn bị gửi kết quả Sin trước
                        tx_start_reg <= 1'b1;
                        tx_fsm       <= 1;
                    end
                end
                1: begin
                    if (!tx_busy) begin // Chờ bộ phát gửi xong chuỗi ASCII của Sin
                        data_to_pc   <= cordic_cos_out; // Chuẩn bị gửi tiếp kết quả Cos
                        tx_start_reg <= 1'b1;
                        tx_fsm       <= 2;
                    end
                end
                2: begin
                    if (!tx_busy) begin // Chờ gửi nốt Cos xong xuôi thì quay về Idle
                        tx_fsm <= 0;
                    end
                end
                default: tx_fsm <= 0;
            endcase
        end
    end

    // --- 5. MẠCH ĐIỀU KHIỂN HIỂN THỊ QUÉT ĐA KÊNH LED 7 THANH (GIẢ ĐỊNH) ---
    // Hiển thị đồng thời dữ liệu Sin (4 LED bên trái) và Cos (4 LED bên phải) dưới dạng mã HEX
    wire [31:0] display_data = {cordic_sin_out, cordic_cos_out};
    
    led_7seg_scan u_led_display (
        .clk(clk),
        .rst(!rst_n),
        .data_in(display_data), // Nhận chuỗi 32-bit (8 ký tự Hex) để hiển thị lên 8 LED
        .an(an),
        .seg(seg)
    );

endmodule
