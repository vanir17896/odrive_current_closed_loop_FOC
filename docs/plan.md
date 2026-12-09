# Kế hoạch viết FOC vòng dòng tối thiểu cho M0

Đây là danh sách hàm để tự viết bản FOC vòng dòng tối thiểu trong `main.c` cho M0. Tên hàm là gợi ý; không cần tạo thêm tầng Platform hay thư viện riêng.

## 1. Khởi tạo và điều khiển công suất

| Hàm | Nhiệm vụ |
| --- | --- |
| `motor_outputs_off()` | Tắt gate và PWM; dùng khi khởi động, dừng hoặc lỗi. |
| `drv8301_transfer()` | Truyền nhận khung SPI, điều khiển CS để đọc/ghi DRV8301. |
| `drv8301_init()` | Cấu hình chế độ PWM, gain đo dòng và bảo vệ; đọc lại xác nhận. |
| `drv8301_read_faults()` | Đọc, giải mã trạng thái lỗi gate driver. |
| `pwm_init()` | Chuẩn bị TIM1, ba cặp PWM, dead-time và giá trị compare ban đầu; giữ đầu ra công suất tắt. |
| `adc_start()` | Arm ADC đo `Ib`/`Ic` và `Vbus` trước khi cho timer phát trigger. |
| `sampling_start()` | Khởi động timer tạo nhịp lấy mẫu; vẫn cho phép giữ đầu ra công suất tắt. |
| `current_offset_calibrate()` | Khi dòng thực bằng 0 và đường đo đã ổn định, lấy trung bình ADC để tìm offset `Ib`/`Ic`. |
| `current_pi_init()` | Đặt `Kp`, `Ki`, chu kỳ `Ts`, giới hạn và xóa tích phân hai PI. |
| `motor_outputs_on()` | Cho phép đầu ra công suất sau khi cấu hình, mẫu đo và trạng thái lỗi hợp lệ. |

## 2. Đọc dòng và góc

| Hàm | Nhiệm vụ |
| --- | --- |
| `read_phase_currents()` | Đổi mẫu ADC `Ib`/`Ic` đã ghép đúng chu kỳ sang ampere, trừ offset, đúng gain/dấu; suy ra `Ia = −Ib − Ic`. |
| `read_vbus()` | Đổi ADC điện áp nguồn sang volt theo đúng cầu chia áp của board. |
| `encoder_init()` | Khởi tạo cách đọc encoder đang dùng: SPI hoặc ABI qua timer. |
| `encoder_update()` | Lấy mẫu góc mới, kiểm tra hợp lệ và lưu góc cơ; SPI cần xử lý phản hồi/lỗi theo encoder. |
| `encoder_align()` | Cấp vector điện áp nhỏ có giới hạn để căn rotor, xác định offset góc điện; xác nhận số cặp cực và chiều encoder bằng bước kiểm tra tương ứng. |
| `get_electrical_angle()` | Từ góc cơ, chiều, số cặp cực và offset tính `θe`, chuẩn hóa về `0..2π`. |

## 3. Toán và vòng điều khiển

| Hàm | Nhiệm vụ |
| --- | --- |
| `clarke()` | `Ia`/`Ib` → `Iα`/`Iβ` trên hệ trục đứng yên. |
| `park()` | `Iα`/`Iβ` và `θe` → `Id`/`Iq` trên hệ trục rotor. |
| `pi_update()` | Một hàm PI dùng cho hai bộ trạng thái d/q: sai số dòng → điện áp; có giới hạn và anti-windup. |
| `limit_voltage()` | Giới hạn vector `Vd`/`Vq` theo `Vbus`; phối hợp giới hạn này với anti-windup của PI. |
| `inverse_park()` | `Vd`/`Vq` và `θe` → `Vα`/`Vβ`. |
| `svpwm()` | `Vα`/`Vβ` và `Vbus` → duty ba pha hợp lệ. |
| `pwm_write()` | Đổi duty thành compare và ghi TIM1 đúng thứ tự pha, đúng cực tính PWM. |
| `current_loop()` | Ghép toàn bộ: đọc mẫu dòng/góc/`Vbus` → Clarke/Park → sai số → PI/giới hạn → inverse Park → SVPWM → ghi PWM. |

## 4. Điều phối, dừng và lỗi

| Hàm | Nhiệm vụ |
| --- | --- |
| `HAL_ADCEx_InjectedConvCpltCallback()` | Nhận mẫu ADC2/ADC3; chỉ chạy `current_loop()` khi đủ cặp mẫu cùng chu kỳ. Lúc hiệu chuẩn thì thu mẫu offset, chưa chạy PI. |
| `motor_fault_check()` | Kiểm tra dòng thực, `Vbus`, góc encoder, giá trị số và lỗi driver; lỗi thì gọi `motor_stop()`. Tránh SPI blocking trong vòng ngắt nhanh. |
| `motor_start()` | Kiểm tra sẵn sàng, reset PI, đặt dòng ban đầu bằng 0 rồi cho phép chạy; tăng dòng đặt có kiểm soát. |
| `motor_stop()` | Ngừng điều khiển, tắt công suất, xóa tích phân và giữ trạng thái lỗi nếu có. |
| `main()` | Khởi tạo một lần; `while (1)` xử lý yêu cầu chạy/dừng, chẩn đoán và quan sát dữ liệu. |

## Thứ tự gọi lúc khởi động

```text
HAL_Init + SystemClock_Config + MX_..._Init
  → motor_outputs_off
  → pwm_init
  → drv8301_init
  → encoder_init
  → current_pi_init
  → adc_start
  → sampling_start
  → current_offset_calibrate
  → encoder_align
  → về trạng thái sẵn sàng
  → motor_start (khi yêu cầu)
```

> **Lưu ý:** `encoder_align()` tự quản lý việc bật/tắt công suất có giới hạn trong giai đoạn căn chỉnh. Chỉ chuyển sang vòng dòng bình thường sau khi căn chỉnh thành công.

## Chuỗi chạy lặp

```text
Đủ cặp mẫu ADC
  → đọc dòng + góc hợp lệ + Vbus
  → Clarke → Park → sai số Id/Iq
  → PI + giới hạn điện áp
  → inverse Park → SVPWM → pwm_write
  → mẫu ADC tiếp theo
```

## Ghi chú triển khai

- Bắt đầu với `Id_ref = 0`, `Iq_ref` nhỏ; chưa cần MTPA, field weakening, sensorless, vòng tốc độ/vị trí hay CAN.
- `Ts` phải khớp nhịp callback thực tế.
- Chỉ có một định nghĩa callback ADC trong bản build.
- Vòng dòng điều khiển mô-men, không giữ tốc độ.
