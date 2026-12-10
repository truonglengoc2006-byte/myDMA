/**
 * app_example.c - Vi du dung myDMA tren STM32F407VET6 + FreeRTOS (CubeIDE).
 *
 * 1) DMA bo nho -> bo nho (DMA2 Stream1) va so voi memcpy bang bo dem DWT.
 * 2) DMA qua SPI1 che do noi vong: noi chan PA7 (MOSI) voi PA6 (MISO) bang 1 soi day.
 *    SPI1_RX = DMA2 Stream2 channel 3, SPI1_TX = DMA2 Stream3 channel 3 (RM0090 bang 44).
 *
 * Luu y khi tich hop:
 *  - Neu CubeMX da sinh DMA2_Stream1/2/3_IRQHandler thi xoa de khong trung ham.
 *  - Bien static trong file nay nam o SRAM thuong (khong phai CCM), DMA truy cap duoc.
 *  - printf() can duoc chuyen huong ra USART (CH340G) bang _write().
 *  - Ban v2: quet nhieu kich thuoc (64 B ... 16 KB), moi kich thuoc do REPS lan va lay
 *    gia tri NHO NHAT (it bi ngat/task khac chen vao nhat), in thanh bang.
 *  - Khong dung printf so thuc (newlib-nano khong in duoc float): tinh so nguyen.
 */
#include "myDMA.h"
#include <stdio.h>
#include <string.h>

#define BUF_BYTES  16384U     /* kich thuoc lon nhat can do */
#define REPS       20U        /* so lan do moi kich thuoc cho M2M va CPU */
#define CPU_MHZ    168U       /* HCLK, dung de doi chu ky -> micro giay */

static const uint32_t k_sizes[] = { 64U, 256U, 1024U, 4096U, 16384U };
#define N_SIZES   (sizeof(k_sizes) / sizeof(k_sizes[0]))

static uint8_t g_src[BUF_BYTES] __attribute__((aligned(4)));
static uint8_t g_dst[BUF_BYTES] __attribute__((aligned(4)));
static uint8_t g_rx [BUF_BYTES] __attribute__((aligned(4)));

static myDMA_Handle_t g_m2m;
static myDMA_Handle_t g_spi_rx;
static myDMA_Handle_t g_spi_tx;

/* ---------------- Ngat DMA ---------------- */
void DMA2_Stream1_IRQHandler(void) { myDMA_IRQHandler(&g_m2m);    }
void DMA2_Stream2_IRQHandler(void) { myDMA_IRQHandler(&g_spi_rx); }
void DMA2_Stream3_IRQHandler(void) { myDMA_IRQHandler(&g_spi_tx); }

/* ---------------- Bo dem chu ky DWT ---------------- */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}
static inline uint32_t dwt_now(void) { return DWT->CYCCNT; }

/* ---------------- SPI1 muc thanh ghi: PA5 SCK, PA6 MISO, PA7 MOSI ---------------- */
static void spi1_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;

    /* PA5/PA6/PA7: Alternate function (10), toc do cao, AF5 */
    GPIOA->MODER   = (GPIOA->MODER   & ~((3U << 10) | (3U << 12) | (3U << 14)))
                   |  ((2U << 10) | (2U << 12) | (2U << 14));
    GPIOA->OSPEEDR |= (3U << 10) | (3U << 12) | (3U << 14);
    GPIOA->AFR[0]   = (GPIOA->AFR[0] & ~((0xFU << 20) | (0xFU << 24) | (0xFU << 28)))
                    |  ((5U << 20) | (5U << 24) | (5U << 28));

    /* Master, NSS mem, 8 bit, fPCLK2/16, mode 0; bat yeu cau DMA cho RX va TX */
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (3U << 3);
    SPI1->CR2 = SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
}

/* Truyen n byte qua SPI1 bang DMA, nhan lai vao rx. Noi vong MOSI-MISO thi rx == tx. */
static myDMA_Status_t spi1_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    myDMA_Status_t st;

    st = myDMA_Periph_Start(&g_spi_rx, &SPI1->DR, rx, n, 100U, NULL, NULL);
    if (st != MYDMA_OK) { return st; }

    st = myDMA_Periph_Start(&g_spi_tx, &SPI1->DR, (void *)tx, n, 100U, NULL, NULL);
    if (st != MYDMA_OK) {
        (void)myDMA_Abort(&g_spi_rx);
        (void)myDMA_Periph_Wait(&g_spi_rx, 10U);   /* nha khoa */
        return st;
    }

    SPI1->CR1 |= SPI_CR1_SPE;                       /* bat SPI sau khi 2 stream san sang */

    st = myDMA_Periph_Wait(&g_spi_tx, 200U);
    {
        myDMA_Status_t st2 = myDMA_Periph_Wait(&g_spi_rx, 200U);
        if (st == MYDMA_OK) { st = st2; }
    }

    while ((SPI1->SR & SPI_SR_BSY) != 0U) { }       /* cho khung cuoi gui xong */
    SPI1->CR1 &= ~SPI_CR1_SPE;
    return st;
}


/* Vong lap sao chep tung tu 32 bit (CPU, khong dung memcpy cua thu vien) */
static void cpu_copy32(uint32_t *dst, const uint32_t *src, uint32_t bytes)
{
    uint32_t n = bytes / 4U, i;
    for (i = 0U; i < n; i++) { dst[i] = src[i]; }
}

/* In so x100 dang "a.bc" khong dung float */
static void print_x100(uint32_t v100)
{
    printf("%lu.%02lu", (unsigned long)(v100 / 100U), (unsigned long)(v100 % 100U));
}

/* Do 1 kich thuoc; tra ve 1 neu moi phep deu dung du lieu */
static int measure_size(uint32_t n)
{
    uint32_t r, t0, t;
    uint32_t dma_min = 0xFFFFFFFFU, cpy_min = 0xFFFFFFFFU, w32_min = 0xFFFFFFFFU;
    int ok = 1;
    myDMA_Status_t st = MYDMA_OK, st_spi;
    uint32_t spi_cyc;

    for (r = 0U; r < REPS; r++) {
        memset(g_dst, 0, n);
        t0 = dwt_now();
        st = myDMA_Copy(&g_m2m, g_dst, g_src, n, 100U);
        t = dwt_now() - t0;
        if (st != MYDMA_OK || memcmp(g_dst, g_src, n) != 0) { ok = 0; }
        if (t < dma_min) { dma_min = t; }

        memset(g_dst, 0, n);
        t0 = dwt_now();
        memcpy(g_dst, g_src, n);
        t = dwt_now() - t0;
        if (t < cpy_min) { cpy_min = t; }

        memset(g_dst, 0, n);
        t0 = dwt_now();
        cpu_copy32((uint32_t *)g_dst, (const uint32_t *)g_src, n);
        t = dwt_now() - t0;
        if (memcmp(g_dst, g_src, n) != 0) { ok = 0; }
        if (t < w32_min) { w32_min = t; }
    }

    /* SPI1 DMA noi vong: do 1 lan (thoi gian chu yeu do toc do SPI, ~5.25 Mbit/s) */
    memset(g_rx, 0, n);
    t0 = dwt_now();
    st_spi = spi1_dma_xfer(g_src, g_rx, n);
    spi_cyc = dwt_now() - t0;
    if (st_spi != MYDMA_OK || memcmp(g_rx, g_src, n) != 0) { ok = 0; }

    printf("%6lu | %7lu | %7lu | %7lu | x", (unsigned long)n,
           (unsigned long)dma_min, (unsigned long)cpy_min, (unsigned long)w32_min);
    print_x100((cpy_min * 100U) / dma_min);
    printf(" | %8lu | %s\r\n", (unsigned long)(spi_cyc / CPU_MHZ), ok ? "OK" : "LOI");
    return ok;
}

/* ---------------- Task demo ---------------- */
void myDMA_DemoTask(void *arg)
{
    myDMA_Config_t c;
    uint32_t i;
    myDMA_Status_t st;
    (void)arg;

    dwt_init();
    spi1_init();

    /* DMA2 Stream1: bo nho -> bo nho */
    memset(&c, 0, sizeof(c));
    c.stream = DMA2_Stream1; c.irqn = DMA2_Stream1_IRQn; c.mode = MYDMA_MODE_M2M;
    c.priority = 1U; c.irq_prio = 6U;
    st = myDMA_Init(&g_m2m, &c);
    if (st != MYDMA_OK) { printf("init m2m loi %d\r\n", (int)st); vTaskDelete(NULL); }

    /* DMA2 Stream2 / Stream3, channel 3: SPI1_RX / SPI1_TX */
    memset(&c, 0, sizeof(c));
    c.stream = DMA2_Stream2; c.irqn = DMA2_Stream2_IRQn; c.mode = MYDMA_MODE_P2M;
    c.channel = 3U; c.width_bytes = 1U; c.priority = 2U; c.irq_prio = 6U;
    st = myDMA_Init(&g_spi_rx, &c);
    if (st != MYDMA_OK) { printf("init spi rx loi %d\r\n", (int)st); vTaskDelete(NULL); }

    memset(&c, 0, sizeof(c));
    c.stream = DMA2_Stream3; c.irqn = DMA2_Stream3_IRQn; c.mode = MYDMA_MODE_M2P;
    c.channel = 3U; c.width_bytes = 1U; c.priority = 1U; c.irq_prio = 6U;
    st = myDMA_Init(&g_spi_tx, &c);
    if (st != MYDMA_OK) { printf("init spi tx loi %d\r\n", (int)st); vTaskDelete(NULL); }

    for (i = 0U; i < BUF_BYTES; i++) { g_src[i] = (uint8_t)(i * 7U + 3U); }

    for (;;) {
        uint32_t k;
        int all_ok = 1;

        printf("\r\n=== myDMA: do M2M va SPI loopback (min cua %lu lan, HCLK %lu MHz) ===\r\n",
               (unsigned long)REPS, (unsigned long)CPU_MHZ);
        printf("  byte | DMA(cy) | memcpy  | loop32  | memcpy/DMA | SPI(us)  | kq\r\n");

        for (k = 0U; k < N_SIZES; k++) {
            if (!measure_size(k_sizes[k])) { all_ok = 0; }
        }
        printf("TONG KET: %s\r\n", all_ok ? "TAT CA DUNG" : "CO LOI");

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
