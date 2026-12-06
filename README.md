# Thiết kế Bộ đồng xử lý CORDIC 16-bit trên FPGA Nexys A7-100T

- **Môn học:** Thiết kế hệ thống số trên FPGA (`EE5427`) — Lớp `CH01`, **Nhóm 26**
- **Giảng viên hướng dẫn:** TS. Nguyễn Lý Thiên Trường
- **Đề bài:** *Thiết kế CORDIC fixed-point 16-bit để tính $\sin(\theta)$, $\cos(\theta)$; khảo sát số vòng lặp (`iteration`), độ sâu đường ống (`pipeline depth`), sai số và PPA (Power – Performance – Area) trên kit phát triển FPGA Digilent Nexys A7-100T (`xc7a100tcsg324-1`).*

### Thành viên thực hiện

| STT | Họ và tên | MSSV |
| :-: | :--- | :---: |
| 1 | Nguyễn Ngọc Trí | `2670185` |
| 2 | Đỗ Thành Minh | `2670170` |
| 3 | Nguyễn Lê Gia Hinh | `2570781` |
| 4 | Ngô Trần Anh Quân | `2670177` |

---

## 1. Kiến trúc Baseline & Hệ thống tổng thể

Toàn bộ thiết kế sử dụng thuật toán **CORDIC chế độ xoay (*Rotation Mode*)**, chuẩn hóa góc modulo $2\pi$ và tiền xoay góc phần tư ($\pm\pi/2$) kết hợp nạp sẵn hệ số bù $1/K_{14} \approx 0{,}607253$, **không sử dụng bộ nhân `DSP48E1` hay `BRAM`** (`0 DSP / 0 BRAM`).

- **Chuẩn số học dùng chung (`cordic_pkg.sv`):**
  - Ngõ vào `phi_in[15:0]`: **Q3.13** signed radian (dải $[-4, +4)\text{ rad}$, phủ trọn $[-\pi, +\pi]$).
  - Ngõ ra `cos_out[15:0]`, `sin_out[15:0]`: **Q2.14** signed ($1\text{ LSB} = 2^{-14}$), dùng `GUARD = 2` bit bảo vệ nội bộ và làm tròn nửa LSB (`ITERATIONS = 14`).

- **Kiến trúc cơ sở đối chứng (`cordic_baseline` — Word-Serial Iterative):**
  - Điều khiển bằng **FSM 7 trạng thái** (`ST_IDLE -> ST_N1 -> ST_N2 -> ST_N3 -> ST_RUN -> ST_RND -> ST_DONE`) với chiến lược reset tối giản (chỉ reset `state`, `busy_q`, `done_q`).
  - Tái sử dụng duy nhất **1 khối vi xoay tổ hợp `cordic_rot_stage`** (kèm *Barrel Shifter* `>>> l_cnt` và bảng hằng số `ATAN_VEC`) qua `ITERATIONS = 14` chu kỳ để tối thiểu hóa diện tích.
  - Đạt `Latency = 19 clk`, nhịp xuất mẫu `CPR = 20 clk/mẫu` (`257 LUT, 152 FF, Fmax = 125,6 MHz` OOC), làm chuẩn tham chiếu *bit-exact* cho kiến trúc tối ưu.

- **Kiến trúc tối ưu đường ống (`cordic_pipeline`) & Top FPGA Wrapper (`cordic_top_nexys7`):**
  - **`cordic_pipeline`**: Trải phẳng 14 tầng `cordic_rot_stage` (dịch bit dây cứng `0 LUT`, thanh ghi dịch hợp lệ `v_q[18:0]`), đạt `Latency = 19 clk` và thông lượng liên tục **`1 mẫu/chu kỳ` (`100 MSPS @ 100 MHz`)**.
  - **`cordic_top_nexys7`**: Đóng gói `cordic_pipeline` + IP `axi_uartlite_0` (`115.200 bps, 8N1`) + FSM AXI4-Lite thuần phần cứng (không CPU mềm), giao tiếp **Downlink 3B** `[CMD | Angle Q3.13]` / **Uplink 4B** `[Cos Q2.14 | Sin Q2.14]`.

---

## 2. Kết quả Tổng hợp & Kiểm chứng

| Mục tiêu / Phiên bản | LUT | FF | DSP / BRAM | $F_{\max}$ (MHz) | Công suất | Thông lượng / Ghi chú |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **`cordic_baseline`** *(OOC)* | 257 | 152 | 0 / 0 | 125,6 | — | `CPR = 20 clk` (`20×` chậm hơn) |
| **`cordic_pipeline`** *(OOC)* | 855 | 875 | 0 / 0 | 202,8 | — | `CPR = 1 clk` (`+61,4%` $F_{\max}$) |
| **`cordic_top_nexys7`** *(Post-Impl)* | 995 (1,57%) | 1.074 (0,85%) | 0 / 0 | **208,99** | **0,126 W** | WNS `+5,215 ns @ 100 MHz` |

- **Độ chính xác (đo trên 2.048 mẫu thực tế & lưới Q3.13):** `WCE = 3,55 LSB`, `MED < 1 LSB` ($\approx 4{,}87 \times 10^{-5}$), khớp *bit-exact* 100% giữa mô phỏng Verilator, Vivado XSim và phần cứng Nexys A7 thật.
- **Kiểm chứng tự động:** Đạt 100% PASS trên Verilator 5.050 (`sim_all`: 408 + 241 + 2.265 checks; `integ_verif`: `TP1–TP9` & `4-Stage Demo`) và Vivado 2023.2 XSim (Real IP).

---

## 3. Cấu trúc thư mục

```text
cordic_group/
├── Makefile                   # Chạy mô phỏng đơn vị (sim_baseline, sim_pipeline, sim_compare, sim_all)
├── README.md                  # Tài liệu tổng quan dự án
├── DEMO.md                    # Kịch bản trình diễn phần cứng trên Nexys A7-100T
├── demo_cordic_uart.py        # Phần mềm Host PC giao tiếp UART (Mode AUTO 2.048 điểm & MANUAL)
├── run_demo_uart_win.sh       # Script chạy demo Python qua cổng COM trên WSL/Windows
├── cordic/
│   ├── rtl/{common,baseline,pipeline,top}/  # Mã nguồn SystemVerilog
│   ├── tb/                    # Testbench đơn vị & XSim
│   ├── xdc/                   # Ràng buộc OOC 100 MHz & chân Nexys A7
│   ├── scripts/               # Tcl tạo project Vivado
│   └── ppa/                   # Script khảo sát PPA & phân tích sai số
├── integ_verif/               # Môi trường kiểm chứng tích hợp Top Wrapper (BFM UART + TP1–TP9)
├── logs/                      # Nhật ký và đồ thị từ các phiên đo trên board thật
├── report/                    # Báo cáo hoàn chỉnh (Source/, images/, cordic/, main.pdf)
└── runtime/                   # Sản phẩm build Vivado (bitstream, reports) & Verilator
```

---

## 4. Hướng dẫn chạy nhanh

- **Mô phỏng kiểm chứng bằng Verilator:**
  ```bash
  make sim_all                  # Kiểm chứng 2 lõi CORDIC thuần & đối chứng sai số
  make -C integ_verif sim_all   # Kiểm chứng tích hợp Top FPGA Wrapper (TP1–TP9 & Demo)
  ```
- **Chạy Demo trên board Nexys A7-100T (sau khi nạp `cordic_top_nexys7.bit`):**
  ```bash
  ./run_demo_uart_win.sh --port COMx   # Thay COMx bằng cổng UART thực tế (vd: COM10)
  ```
