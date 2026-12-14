# myDMA – Thư viện DMA mức thanh ghi dưới FreeRTOS trên STM32F407VET6

Đề tài môn **Hệ điều hành thời gian thực (RTOS)** – Trường Đại học Sư phạm Kỹ thuật TP.HCM, Khoa Đào tạo Tiên tiến.

- **Giảng viên hướng dẫn:** PGS.TS Võ Minh Huân
- **Lớp:** 24119FIE2 – Nhóm 9

| Thành viên | MSSV | Phụ trách |
| --- | --- | --- |
| Trương Lê Ngọc | 24119067 | Thư viện myDMA |
| Nguyễn Tất Thành | 24119083 | Phần cứng, bộ nhớ |
| Bùi Phú Đạt | 24119025 | RTOS, demo, báo cáo, video |

## Giới thiệu

`myDMA` là thư viện điều khiển bộ DMA của STM32F407 **trực tiếp bằng thanh ghi** (không dùng `HAL_DMA_*`), chạy dưới **FreeRTOS**:

- Ba chế độ: bộ nhớ → bộ nhớ (chỉ DMA2), ngoại vi → bộ nhớ, bộ nhớ → ngoại vi.
- Task gọi hàm rồi **ngủ** trong lúc DMA chạy; ngắt DMA đánh thức task bằng semaphore.
- An toàn khi nhiều task dùng chung một stream (mỗi stream có một khóa).
- Tự **chia khối** khi vượt 65535 phần tử, tự chọn độ rộng 32/16/8 bit theo địa chỉ và độ dài.
- Kiểm tra địa chỉ: từ chối vùng CCM (DMA không truy cập được) và đích là flash.
- Có hết giờ (`ERR_TIMEOUT`), hủy giao dịch (`myDMA_Abort`), và kiểu callback không chặn.

Phạm vi: DMA trong SRAM nội của chip (không dùng RAM ngoài). Phần AI / cảm biến rung trong tên đề tài ban đầu **chưa được thực hiện**.

## Phần cứng

- Board **DevEBox STM32F4VE** (STM32F407VET6, Cortex-M4F 168 MHz, 512 KB flash, 192 KB SRAM).
- Mạch nạp ST-Link (SWD).
- Cáp USB–UART (CH340G) để xem kết quả.

| Kết nối | Chân trên board |
| --- | --- |
| Dây nối vòng SPI1 (demo DMA ngoại vi) | **PA7 (MOSI) ↔ PA6 (MISO)** |
| USB–UART: RX của cáp | PA9 (USART1_TX) |
| USB–UART: TX của cáp | PA10 (USART1_RX) |
| USB–UART: GND | GND |
| ST-Link: SWDIO / SWCLK / GND | PA13 / PA14 / GND |

UART: **115200 baud**, 8N1.

## Cấu trúc mã nguồn

| File | Nội dung |
| --- | --- |
| `Core/Inc/myDMA.h` | Kiểu dữ liệu và API của thư viện |
| `Core/Src/myDMA.c` | Cài đặt thư viện (thanh ghi, ngắt, đồng bộ FreeRTOS) |
| `Core/Src/app_example.c` | Chương trình demo: đo tốc độ, SPI nối vòng, 15 kiểm thử đường lỗi |
| `Core/Src/main.c` | Khởi tạo (CubeMX), chuyển `printf` ra USART1, tạo task demo |

Phần thư viện chỉ gồm `myDMA.h` và `myDMA.c`. Các file còn lại do STM32CubeMX sinh ra hoặc là chương trình thử.

## API chính

```c
myDMA_Status_t myDMA_Init(myDMA_Handle_t *h, const myDMA_Config_t *cfg);
myDMA_Status_t myDMA_DeInit(myDMA_Handle_t *h);
myDMA_Status_t myDMA_Copy(myDMA_Handle_t *h, void *dst, const void *src,
                          size_t bytes, uint32_t timeout_ms);          /* chờ xong */
myDMA_Status_t myDMA_Copy_IT(myDMA_Handle_t *h, void *dst, const void *src,
                             size_t bytes, uint32_t lock_timeout_ms,
                             myDMA_Callback_t cb, void *arg);          /* callback */
myDMA_Status_t myDMA_Periph_Start(myDMA_Handle_t *h, volatile void *periph_reg,
                                  void *mem, uint32_t items, uint32_t lock_timeout_ms,
                                  myDMA_Callback_t cb, void *arg);
myDMA_Status_t myDMA_Periph_Wait(myDMA_Handle_t *h, uint32_t timeout_ms);
myDMA_Status_t myDMA_Abort(myDMA_Handle_t *h);
myDMA_State_t  myDMA_GetState(const myDMA_Handle_t *h);
void           myDMA_IRQHandler(myDMA_Handle_t *h);   /* gọi trong DMAx_Streamy_IRQHandler */
```

Ví dụ copy bộ nhớ → bộ nhớ:

```c
static myDMA_Handle_t g_m2m;
void DMA2_Stream1_IRQHandler(void) { myDMA_IRQHandler(&g_m2m); }

myDMA_Config_t c = {0};
c.stream = DMA2_Stream1; c.irqn = DMA2_Stream1_IRQn; c.mode = MYDMA_MODE_M2M;
c.priority = 1U; c.irq_prio = 6U;     /* irq_prio >= configMAX_SYSCALL_INTERRUPT_PRIORITY */
myDMA_Init(&g_m2m, &c);

myDMA_Copy(&g_m2m, dst, src, 4096U, 100U);   /* task ngủ trong lúc DMA chạy */
```

Mã trả về: `0 OK`, `1 ERR_PARAM`, `2 ERR_ADDR`, `3 ERR_BUSY`, `4 ERR_TIMEOUT`, `5 ERR_XFER`, `6 ERR_OS`.

## Build và nạp

1. Mở thư mục trong **VS Code + STM32Cube extension**, chọn preset **Debug**, bấm **Build**. Kết quả: `build/Debug/myDMA.elf`.
2. Nạp bằng ST-Link (Run and Debug trong VS Code, hoặc STM32CubeProgrammer → *Erasing & Programming* → chọn file `.elf` → *Start Programming*).
3. Mở terminal ở cổng COM của CH340, 115200 baud, nhấn **Reset**.

## Kết quả

Mỗi vòng (5 giây một lần), chương trình in kết quả 15 kiểm thử, bảng đo và dòng độ bền.

### Đo tốc độ copy

Debug (-O0), HCLK 168 MHz, mỗi kích thước lấy giá trị nhỏ nhất của 20 lần (đơn vị: chu kỳ CPU). SPI1 chạy 5,25 Mbit/s, đo 1 lần.

| Byte | myDMA | memcpy | loop32 | memcpy/DMA | SPI (µs) | Kết quả |
| --- | --- | --- | --- | --- | --- | --- |
| 64 | 2778 | 366 | 469 | ×0,13 | 128 | OK |
| 256 | 3961 | 1326 | 1669 | ×0,33 | 421 | OK |
| 1024 | 5400 | 5166 | 6469 | ×0,95 | 1591 | OK |
| 4096 | 8661 | 20526 | 25669 | ×2,36 | 6272 | OK |
| 16384 | 24027 | 81977 | 102799 | ×3,41 | 24997 | OK |

- Dưới khoảng 1 KB, `memcpy` nhanh hơn vì DMA có chi phí cố định (kiểm tra, khóa, ngắt, chuyển task).
- Ở 16 KB, DMA đạt khoảng 114,6 MB/s so với 33,6 MB/s của `memcpy` (nhanh hơn khoảng 3,4 lần).
- SPI bằng DMA đạt 99,9% tốc độ lý thuyết ở 16 KB (5,24 / 5,25 Mbit/s).
- Báo cáo dùng lần đo với phiên bản `app_example.c` trước đó; số liệu lệch dưới 1% so với bảng này.

### Kiểm thử đường lỗi (chạy trên board): 15/15 đạt

| Mã | Kiểm thử | Kết quả mong đợi |
| --- | --- | --- |
| T1 | `Copy_IT`: callback, dữ liệu, nhả khóa | OK |
| T2 | Nguồn là flash | OK |
| T3 | Địa chỉ lẻ, độ dài lẻ, không ghi tràn | OK |
| T4 | Đích/nguồn ở CCM, đích là flash | ERR_ADDR |
| T5 | Hết giờ (timeout 0 với 16 KB), copy sau vẫn đúng | ERR_TIMEOUT |
| T6 | `Abort` giữa chừng, copy sau vẫn đúng | ERR_XFER |
| T7a–c | Hai task dùng chung một stream (3 mức ưu tiên), 50/50 mỗi task | OK |
| T8 | Stream đang bận | ERR_BUSY |
| T9 | Tham số sai | ERR_PARAM |
| T10 | `Abort` khi rảnh | OK |
| T11 | `DeInit` rồi dùng lại, `Init` lại | OK |
| T12 | `Init` sai cấu hình | ERR_PARAM |
| T13 | Ngoại vi sai tham số / địa chỉ | ERR_ADDR / ERR_PARAM |
| T14 | Ngoại vi hết giờ, SPI sau vẫn chạy | ERR_TIMEOUT |
| T15 | DMA M2M chạy song song với SPI DMA | OK |

### Độ bền

```
DO BEN: vong 31  | 166 s | vong loi 0 | heap trong 9416 B (min 7992 B) | stack task con 851 tu
DO BEN: vong 171 | 942 s | vong loi 0 | heap trong 9416 B (min 7992 B) | stack task con 851 tu
```

171 vòng liên tiếp (khoảng 16 phút) không lỗi; heap trống không đổi dù đã tạo/xóa task 513 lần và `DeInit`/`Init` lại 171 lần, tức không rò rỉ bộ nhớ trong thời gian chạy này.

## Hạn chế

- Số đo ở bản Debug (-O0); chưa đo lại ở bản tối ưu.
- Chưa đo mức tải CPU được giải phóng trong lúc DMA chạy.
- Chia khối khi vượt 65535 phần tử và lỗi truyền thật (cờ TE) chỉ được kiểm tra bằng bài test trên máy tính (thanh ghi giả), vì board không đủ RAM trống và thư viện đã chặn địa chỉ sai từ trước.
- Chưa chạy liên tục hàng giờ.
- Phần AI / cảm biến rung chưa thực hiện.

## Tài liệu tham khảo

- STMicroelectronics, *RM0090 Reference manual – STM32F405/415, STM32F407/417, STM32F427/437 and STM32F429/439*, chương DMA controller.
- FreeRTOS Kernel documentation (semaphore, task, interrupt priority).
