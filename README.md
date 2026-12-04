# DSPIC33_SPWM.X

Firmware cho inverter sin sử dụng vi điều khiển **Microchip dsPIC33EP128MC504-I/PT**. Dự án tạo sóng SPWM đơn cực 3 mức bằng hai module PWM complementary, hỗ trợ điều áp PI, bảo vệ lỗi và giao tiếp **Modbus RTU slave** qua UART1.

> ⚠️ **Cảnh báo:** Đây là dự án điều khiển công suất cao. Không nạp hoặc chạy trên phần cứng thực cho đến khi đã kiểm tra datasheet, sơ đồ mạch, đảo chiều cổng IR2110, dead-time, tín hiệu feedback và nguồn làm việc đầy đủ. Thao tác sai có thể gây ngắn mạch, hỏng linh kiện hoặc nguy hiểm do điện áp cao.

## Tính năng

- Chọn tần số đầu ra 50 Hz hoặc 60 Hz
- Sóng mang SPWM xấp xỉ 20 kHz
- Điều khiển hai chân cầu complementary có dead-time phần cứng
- Điều áp vòng kín PI dựa trên tín hiệu VFB
- Soft-start nhanh 500 ms hoặc chậm 1500 ms
- Feedback và bảo vệ: quá dòng, quá áp, thấp áp, quá nhiệt và tự kiểm tra comparator
- Máy trạng thái boot, idle, precharge, soft-start, run và fault
- Watchdog ~1 giây và giám sát clock thất bại
- Slave Modbus RTU 115200 baud để giám sát và cấu hình
- Công cụ Python có giao diện Tkinter, chế độ CLI và chế độ mô phỏng

## Kiến trúc và gán chân

| Thông số | Giá trị |
|---|---:|
| Vi điều khiển | dsPIC33EP128MC504-I/PT |
| Thạch anh | 8 MHz |
| Fosc sau PLL | 140 MHz |
| FCY | 70 MIPS |
| Sóng mang PWM | ~20 kHz |
| Tần số đầu ra | 50/60 Hz |
| Modbus | UART1, 115200 baud, 8-N-1 |

| Chân | Chức năng |
|---|---|
| RC0 | SD của hai IR2110; mức cao để tắt |
| RC1 | Điều khiển quạt |
| RC3 | LED trạng thái |
| RA0/AN0 | TFB - feedback nhiệt độ |
| RA1/AN1 | VFB - feedback điện áp |
| RB0/AN2 | IFB - feedback dòng |
| RB7 | TX Modbus U1TX |
| RB8 | RX Modbus U1RX |
| RB9/RB10 | Chọn dead-time bằng jumper |
| RB4 | FLT32/Class B fault |

> Gán chân và tên thanh ghi cần đối chiếu trực tiếp với datasheet **DS70000657** và header `p33EP128MC504.h` của MPLAB XC16 trước khi nạp firmware.

## Cấu trúc dự án

| Tệp/thư mục | Nội dung |
|---|---|
| `main.c` | Khởi tạo clock/PWM/ADC/UART, ISR, máy trạng thái, PI và bảo vệ |
| `modbus_core.c` | Lõi xử lý Modbus RTU độc lập với phần cứng |
| `modbus_core.h` | Giao diện, hằng số và mã lỗi của lõi Modbus |
| `inverter_tool.py` | Công cụ PC CLI/GUI, hỗ trợ thiết bị thật và mô phỏng |
| `Makefile` | Makefile tạo bởi MPLAB/NetBeans |
| `nbproject/` | Cấu hình dự án MPLAB X/NetBeans |
| `.generated_files/` | File build được sinh ra |
| `dist/` | Firmware/build artifact |

## Xây dựng firmware

Dự án được thiết kế để mở bằng **MPLAB X IDE** với trình biên dịch **XC16**.

1. Mở thư mục `DSPIC33_SPWM.X` trong MPLAB X.
2. Chọn thiết bị **dsPIC33EP128MC504-I/PT**.
3. Kiểm tra lại các configuration bits, gán chân PPS, PWM, ADC và Modbus.
4. Build project trong MPLAB X.
5. Nạp bằng bộ lập trình ICSP/PGD1/PGC1; chú ý:
   - `PGED1`: RB2
   - `PGEC1`: RB3

## Cài đặt công cụ PC

Yêu cầu Python 3.8 trở lên.

```bash
pip install pyserial
```

Chạy chế độ mô phỏng:

```bash
python3 inverter_tool.py --sim
```

Chạy cửa sổ giám sát thiết bị thật:

```bash
python3 inverter_tool.py --port COM3 --baud 115200
```

Chạy dòng lệnh:

```bash
python3 inverter_tool.py --cli --port COM3 --baud 115200
```

Ghi dữ liệu ra CSV:

```bash
python3 inverter_tool.py --cli --port COM3 --csv inverter.csv
```

Ví dụ cấu hình từ CLI:

```bash
python3 inverter_tool.py --cli --sim --duration 20
python3 inverter_tool.py --cli --port COM3 --start
python3 inverter_tool.py --cli --port COM3 --stop
python3 inverter_tool.py --cli --port COM3 --clear
python3 inverter_tool.py --cli --port COM3 --freq 60
python3 inverter_tool.py --cli --port COM3 --kp 12 --ki 8 --ss-ms 1500
python3 inverter_tool.py --cli --port COM3 --vfb-target 1861 --ifb-trip 806
```

## Giao thức Modbus RTU

- Slave address mặc định: `1`
- Baud: `115200`
- Hỗ trợ: `0x03`, `0x04`, `0x06`, `0x10`
- Địa chỉ `0` là broadcast; frame ghi broadcast không được phản hồi

### Bản đồ thanh ghi

| Địa chỉ | Quyền | Ý nghĩa | Giới hạn |
|---:|---|---|---|
| 0 | R | State: 0 BOOT, 1 IDLE, 2 PRECHARGE, 3 SOFTSTART, 4 RUN, 5 FAULT | - |
| 1 | R | Fault: 0 none, 2 OC, 3 OV, 4 UV, 5 OT, 6 SELFTEST | - |
| 2 | R | Hệ số điều chế Q15; 32767 tương ứng 1.0 | - |
| 3 | R | VFB trung bình, mức ADC 12-bit | - |
| 4 | R | IFB đã lọc, mức ADC | - |
| 5 | R | TFB đã lọc, mức ADC | - |
| 6 | R | Nhiệt độ x10 °C; -999 nghĩa là không có cảm biến hợp lệ | - |
| 7 | RW | Tần số đầu ra | 50 hoặc 60 |
| 8 | RW* | Mục tiêu VFB | 500..2500 |
| 9 | RW* | Ngưỡng IFB quá dòng | 100..1000 |
| 10 | RW | Hằng số PI Kp | 0..64 |
| 11 | RW | Hằng số PI Ki | 0..64 |
| 12 | RW | Thời gian soft-start | 100..10000 ms |
| 13 | RW | Command: 1 chạy, 2 dừng, 3 xóa lỗi | - |
| 14 | R | Uptime low 16-bit | giây |
| 15 | R | Uptime high 16-bit | giây |
| 16 | R | Số lần thử lại hiện tại | - |
| 17 | R | Phiên bản firmware | `0x0102` |
| 18 | RW | Ghi khóa/mở khóa bảo vệ | `0xA55A` |

Các thanh ghi `*` yêu cầu mở khóa bằng thanh ghi `18` trong vòng 30 giây.

## Máy trạng thái

```text
BOOT -> IDLE -> PRECHARGE -> SOFTSTART -> RUN
  |                    |            |
  +------------------> FAULT <-------+
```

- **BOOT:** Khởi tạo, tự kiểm tra và chờ
- **IDLE:** Tắt PWM và giữ SD ở mức cao
- **PRECHARGE:** Bật low-side để nạp bootstrap trong 20 ms
- **SOFTSTART:** Tăng độ điều chế trong 500 hoặc 1500 ms
- **RUN:** Điều khiển PI và giám sát quá/thấp áp
- **FAULT:** Tắt PWM, lưu mã lỗi và chờ thử lại hoặc xóa lỗi

## Cấu hình quan trọng trong `main.c`

Các hằng mặc định cần được kiểm tra theo mạch thực tế:

```c
#define FORCE_FREQ_HZ       50
#define FORCE_SOFT          1
#define PWM_PERIOD_TCY      3498u
#define PWM_CLK_MULT        2u
#define DT_DEFAULT_NS       1000u
#define M_MAX_Q15           31130u
#define VFB_TARGET          1861
#define IFB_TRIP            806
#define MB_BAUD             115200UL
#define MB_UNLOCK_KEY       0xA55Au
```

### Hệ thống bảo vệ

- Quá dòng bằng ADC IFB; có thể kết hợp comparator phần cứng
- `USE_HW_OC_FAULT = 0` mặc định: bảo vệ chủ yếu chạy trong ISR ADC
- Quá áp: 125% mục tiêu VFB
- Thấp áp: 60% mục tiêu VFB
- Quá nhiệt: 85.0 °C
- Sau lỗi, firmware thử lại tối đa 5 lần với khoảng cách 5 giây

## Quy trình thử trên bàn

1. Không kết nối tải hoặc dùng tải thấp.
2. Kiểm tra sơ đồ và toàn bộ code với datasheet dsPIC33EP128MC504.
3. Xác nhận `SD`, `PWM1`, `PWM2`, feedback và dead-time bằng oscilloscope.
4. Kiểm tra clock 140 MHz/FCY 70 MIPS và tần số PWM thực tế.
5. Kiểm tra ADC feedback ở trạng thái không tải.
6. Kiểm tra watchdog, reset, fault và trạng thái an toàn.
7. Bật chế độ mô phỏng trước khi thử Modbus trên phần cứng.
8. Chỉ tăng điện áp và tải sau khi các bước trên đều ổn.

## Giấy phép

Repository chưa khai báo license. Cần xác nhận giấy phép trước khi sử dụng hoặc phân phối dự án.