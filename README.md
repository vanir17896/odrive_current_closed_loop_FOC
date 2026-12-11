# ODrive v3.6 (56V) — Current Closed-Loop FOC (A2212 1000KV)

Firmware bare-metal STM32F405RGT6 điều khiển **vòng dòng kín FOC (8 kHz)** cho động cơ BLDC **A2212 1000KV** (7 đôi cực) và encoder từ **AS5047P** (SPI3, CS = `PA3/GPIO_4`) trên kênh `M0` của **ODrive v3.6 (56V)**.

> Tài liệu phân tích chi tiết các module và luồng móc nối: `docs/Bao_cao_he_thong_FOC_ODrive_v36.pdf`

---

## 1. Thông số mặc định (`Inc/motor_foc.h`)

| Tham số | Giá trị | Ghi chú |
|---|---|---|
| Tần số PWM / Vòng dòng | `24 kHz` / `8 kHz` (`Ts = 125 µs`) | TIM1 Center-Aligned, lấy mẫu đáy sóng |
| PI dòng (`Kp`, `Ki`) | `0.03f`, `60.0f` | Khởi đầu an toàn cho A2212 |
| Giới hạn áp PI (`v_limit`) | `±1.5 V` | Chỉnh nóng được qua `motor_foc_set_pi()` |
| Giới hạn dòng đặt (`|Id|, |Iq|`) | `±2.0 A` | Tự động clamp |
| Ngắt quá dòng / Áp bus | `6.0 A` / `6..56 V` | Tự động `foc_trip()` tắt PWM |
| Trở xả (`brake_resistor`) | **TẮT** (`MOTOR_FOC_USE_BRAKE_RESISTOR = 0`) | Chỉ bật khi đã đấu trở xả vào cọc `AUX` và cấu hình `brake_resistor_config_t` |

---

## 2. Build & Kết nối GDB CLI

### Build firmware
```bash
cmake --preset Debug
cmake --build --preset Debug
```
File ELF sau khi build: `build/Debug/Odrive_current_closed_loop.elf`

### Mở OpenOCD (Terminal 1)
```bash
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg
```

### Nạp và debug bằng GDB CLI (Terminal 2)
```bash
arm-none-eabi-gdb build/Debug/Odrive_current_closed_loop.elf
```
Bên trong GDB:
```gdb
target extended-remote :3333
monitor reset halt
load
monitor reset run
```
Khi chạy lên, motor sẽ tự nhích và quét nhẹ 2 vòng điện xuôi/ngược (`encoder_align`) rồi dừng hẳn (`MOE = 0`).

---

## 3. Quy trình test vòng dòng kín trên GDB CLI

**Chuẩn bị trước khi cấp nguồn:** tháo cánh quạt/tải khỏi trục A2212; cấp nguồn bench **12 V**, giới hạn dòng **2 A – 3 A**.

### Bước 1: Kiểm tra khởi tạo (motor đang OFF)
Nhấn `Ctrl+C` trên GDB rồi gõ:
```gdb
p g_enc_ok
p g_drv_ok
p g_adc_ok
p g_cal_ok
p g_align_ok
p g_foc
```
- **ĐẠT:** cả 5 cờ đều là `true`, `g_foc.running == false`, `g_foc.faults == 0`, `g_foc.vbus` khớp đồng hồ (~12 V), `g_foc.loop_count` tăng đều (~8000/s).

### Bước 2: Bật vòng dòng giữ `0 A`
```gdb
set var g_id_ref = 0.0f
set var g_iq_ref = 0.0f
set var g_motor_cmd = 1
c
```
Chạy 1–2 giây → `Ctrl+C` → `p g_foc`.
- **ĐẠT:** `running == true`, `faults == 0`, motor đứng yên không rung, `id ≈ 0`, `iq ≈ 0`.

### Bước 3: Test trục D — khóa rotor tại chỗ (`Id_ref = 0.5 A`)
```gdb
set var g_id_ref = 0.5f
set var g_iq_ref = 0.0f
c
```
Chạy 1–2 giây → `Ctrl+C` → `p g_foc`.
- **ĐẠT:** rotor khóa nhẹ tại chỗ, `faults == 0`, `id ≈ 0.5 A`, `iq ≈ 0 A`, `0 < vd < 1.5 V`.
- Nếu giật mạnh hoặc trip `faults == 4`: kiểm tra dấu `CURRENT_SENSE_SIGN` trong `Inc/current_sense.h`.

### Bước 4: Test trục Q — tạo mô-men quay 2 chiều (`Iq_ref = ±0.5 A`)
```gdb
set var g_id_ref = 0.0f
set var g_iq_ref = 0.5f
c
```
Đảo chiều:
```gdb
set var g_iq_ref = -0.5f
c
```
- **ĐẠT:** motor quay êm và tăng tốc nhanh cả 2 chiều (do chế độ Torque Control không tải), `faults == 0`, `id ≈ 0`, `iq` bám `iq_ref`.
- *Lưu ý:* Với A2212 1000KV, ở `0.2 A` dòng vẫn bám đúng nhưng thường chưa thắng nổi ma sát/cogging nên trục đứng yên; ngưỡng tự quay khoảng `0.35 A – 0.5 A`.

### Bước 5: Dừng an toàn
```gdb
set var g_id_ref = 0.0f
set var g_iq_ref = 0.0f
set var g_motor_cmd = 0
c
```
Xác nhận `g_foc.running == false` và trục quay trơn bằng tay trước khi tắt nguồn.

---

## 4. Chỉnh nóng PI & Tra cứu mã lỗi

### Chỉnh PI trực tiếp trên GDB (không cần nạp lại)
```gdb
call motor_foc_set_pi(0.01f, 20.0f, 1.5f)
c
```
*(Chỉnh cố định trong `Inc/motor_foc.h`, không chỉnh ở `current_pi_init()` trong `Src/main.c`.)*

### Bảng mã lỗi `g_foc.faults` (bitmask)

| Giá trị | Cờ lỗi | Nguyên nhân |
|---:|---|---|
| `0` | `NONE` | Bình thường |
| `1` | `DRV` | Chân `nFAULT` (PD2) xuống LOW (lỗi từ DRV8301) |
| `2` | `VBUS` | `Vbus` ngoài khoảng `6..56 V` hoặc NaN |
| `4` | `OVERCURRENT` | Dòng pha vượt `6.0 A` |
| `8` | `ENCODER` | Lỗi SPI3 / parity / flag từ AS5047P |
| `16` | `BRAKE` | Lỗi từ `brake_resistor` (khi bật macro) |
| `32` | `NAN` | Giá trị dòng pha NaN/Inf |
