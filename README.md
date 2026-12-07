# CORDIC Fixed-Point 16-bit trên FPGA Nexys A7-100T

- **Môn học:** Thiết kế hệ thống số trên FPGA (`EE5427`)
- **GVHD:** TS. Nguyễn Lý Thiên Trường
- Lớp `CH01`, Nhóm `26`
- **Đề bài:** Thiết kế CORDIC 16-bit tính $\sin(\theta)$, $\cos(\theta)$; khảo sát số vòng lặp (`iteration`), độ sâu đường ống (`pipeline depth`), sai số và PPA trên kit Digilent Nexys A7-100T (`xc7a100tcsg324-1`).
- **Thành viên:**
  - Nguyễn Ngọc Trí `2670185`
  - Đỗ Thành Minh `2670170`
  - Nguyễn Lê Gia Hinh `2570781`
  - Ngô Trần Anh Quân `2670177`

## Tổng quan kiến trúc & Kết quả

- **Chuẩn số học (`0 DSP, 0 BRAM`):** Rotation Mode (`ITERATIONS = 14`, `GUARD = 2`), góc vào `Q3.13` ($[-4, +4)\text{ rad}$), ngõ ra `Q2.14`, chuẩn hóa modulo $2\pi$ và tiền xoay $\pm\pi/2$.
- **Ba phiên bản triển khai:**
  - `cordic_baseline`: Tuần tự lặp FSM 7 trạng thái, tái sử dụng 1 tầng xoay (`Latency = 19 clk`, `CPR = 20 clk/mẫu`).
  - `cordic_pipeline`: Đường ống 19 tầng trải phẳng (`Latency = 19 clk`, `CPR = 1 clk/mẫu`, `100 MSPS @ 100 MHz`).
  - `cordic_top_nexys7`: Đóng gói `cordic_pipeline` + `axi_uartlite_0` (`115.200 bps, 8N1`, khung `3B/4B`) + FSM AXI4-Lite thuần phần cứng.

| Phiên bản | LUT | FF | DSP / BRAM | $F_{\max}$ (MHz) | Thông lượng / Ghi chú |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `cordic_baseline` *(OOC)* | 257 | 152 | 0 / 0 | 125,6 | `CPR = 20 clk` |
| `cordic_pipeline` *(OOC)* | 855 | 875 | 0 / 0 | 202,8 | `CPR = 1 clk` |
| `cordic_top_nexys7` *(Post-Impl)* | 995 | 1.074 | 0 / 0 | 208,99 | `0,126 W`, `WCE = 3,55 LSB`, `MED < 1 LSB` |

## Chạy mô phỏng

```bash
make sim_all                         # Mô phỏng Verilator 2 lõi thuần & đối chứng sai số
make -C integ_verif sim_all          # Mô phỏng tích hợp Top Wrapper (TP1–TP9 & Demo)
./run_demo_uart_win.sh --port COMx   # Demo UART trên board Nexys A7-100T (xem DEMO.md)
```
