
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

/* Cau hinh stream M2M (dung khi khoi dong va khi Init lai o T11) */
static void m2m_cfg(myDMA_Config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->stream = DMA2_Stream1; c->irqn = DMA2_Stream1_IRQn; c->mode = MYDMA_MODE_M2M;
    c->priority = 1U; c->irq_prio = 6U;
}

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

/* Bat dau truyen n byte qua SPI1 bang DMA (khong cho). Ket thuc bang spi1_dma_end(). */
static myDMA_Status_t spi1_dma_begin(const uint8_t *tx, uint8_t *rx, uint32_t n)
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
    return MYDMA_OK;
}

/* Cho 2 stream SPI xong, tat SPI. */
static myDMA_Status_t spi1_dma_end(void)
{
    myDMA_Status_t st = myDMA_Periph_Wait(&g_spi_tx, 200U);
    {
        myDMA_Status_t st2 = myDMA_Periph_Wait(&g_spi_rx, 200U);
        if (st == MYDMA_OK) { st = st2; }
    }

    while ((SPI1->SR & SPI_SR_BSY) != 0U) { }       /* cho khung cuoi gui xong */
    SPI1->CR1 &= ~SPI_CR1_SPE;
    return st;
}

/* Truyen n byte qua SPI1 bang DMA, nhan lai vao rx. Noi vong MOSI-MISO thi rx == tx. */
static myDMA_Status_t spi1_dma_xfer(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    myDMA_Status_t st = spi1_dma_begin(tx, rx, n);
    if (st != MYDMA_OK) { return st; }
    return spi1_dma_end();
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

/* ---------------- Kiem thu duong loi (chay moi vong, truoc bang ket qua) ----------------
 * T1  Copy_IT: callback duoc goi trong ngat, du lieu dung, khoa duoc nha.
 * T2  Nguon la flash.
 * T3  Dia chi le / do dai le (do rong 1 byte), khong ghi tran ra ngoai vung dich.
 * T4  Tu choi dia chi CCM va dich la flash (ERR_ADDR), khong chay DMA.
 * T5  Het gio: timeout 0 voi copy 16 KB -> ERR_TIMEOUT, lan copy sau van dung.
 * T6  Abort giua chung: callback nhan ERR_XFER, ve IDLE, lan copy sau van dung.
 * T7  Hai task cung dung 1 stream: a) cung muc uu tien, b) task B cao hon, c) task B thap hon.
 * T8  Stream dang ban: Copy_IT 16 KB dang chay, Copy timeout 0 -> ERR_BUSY; lan dau van dung.
 * T9  Tham so sai: con tro NULL, do dai 0, Copy_IT khong callback, handle sai che do -> ERR_PARAM.
 * T10 Abort khi khong co giao dich: tra OK, khong goi callback, stream van dung duoc.
 * T11 DeInit roi dung lai: Copy bi tu choi (ERR_PARAM), Init lai thi chay dung.
 * T12 Init sai cau hinh: kenh > 7, DMA1 cho M2M, irq_prio qua cao, priority > 3 -> ERR_PARAM.
 * T13 Ngoai vi sai: bo dem CCM / flash cho P2M (ERR_ADDR), > 65535 phan tu,
 *     Periph_Wait khi chua Start, Periph_Start tren handle M2M (ERR_PARAM).
 * T14 Ngoai vi het gio: Periph_Start SPI RX khong bat SPI, Periph_Wait 10 ms -> ERR_TIMEOUT,
 *     sau do SPI chay lai binh thuong.
 * T15 DMA song song: copy M2M (Stream1) trong luc SPI DMA (Stream2/3) dang chay.
 */
static volatile uint32_t   et_cb_count;
static volatile myDMA_Status_t et_cb_status;
static volatile uint32_t   et_b_ok, et_b_running;
static myDMA_Handle_t      et_tmp;     /* handle nhap cho T12 (DMA2 Stream0, khong dung) */

static void et_cb(void *arg, myDMA_Status_t st)   /* chay trong ngat: chi ghi bien */
{
    (void)arg;
    et_cb_count++;
    et_cb_status = st;
}

static int et_report(const char *name, int pass, myDMA_Status_t st)
{
    printf("  %-44s : %s (st=%d)\r\n", name, pass ? "DAT" : "KHONG DAT", (int)st);
    return pass;
}

/* Cho handle ve IDLE (dung sau Copy_IT); toi da ~100 ms */
static void et_wait_idle(void)
{
    uint32_t k;
    for (k = 0U; (k < 100U) && (myDMA_GetState(&g_m2m) == MYDMA_STATE_BUSY); k++) {
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

/* Copy 1 KB va kiem tra: dung de xac nhan stream con dung duoc */
static int et_copy_ok(void)
{
    memset(g_dst, 0, 1024U);
    return (myDMA_Copy(&g_m2m, g_dst, g_src, 1024U, 100U) == MYDMA_OK) &&
           (memcmp(g_dst, g_src, 1024U) == 0);
}

#define ET_N_B    50U
#define ET_BYTES  4096U

/* Task phu cho T7: copy g_src -> g_rx lien tuc tren cung handle g_m2m */
static void et_task_b(void *arg)
{
    uint32_t i;
    (void)arg;
    for (i = 0U; i < ET_N_B; i++) {
        memset(g_rx, 0, ET_BYTES);
        if ((myDMA_Copy(&g_m2m, g_rx, g_src, ET_BYTES, 100U) == MYDMA_OK) &&
            (memcmp(g_rx, g_src, ET_BYTES) == 0)) {
            et_b_ok++;
        }
    }
    et_b_running = 0U;
    vTaskDelete(NULL);
}

/* T7: task A (task hien tai) va task B (muc uu tien prio_b) cung copy tren g_m2m */
static int et_contend(const char *name, UBaseType_t prio_b)
{
    uint32_t i, a_ok = 0U;
    int pass;

    if (et_b_running != 0U) {             /* task B vong truoc chua xong: khong chay chong */
        return et_report(name, 0, MYDMA_ERR_BUSY);
    }
    et_b_ok = 0U; et_b_running = 1U;
    if (xTaskCreate(et_task_b, "etB", 256, NULL, prio_b, NULL) != pdPASS) {
        et_b_running = 0U;
        return et_report(name, 0, MYDMA_ERR_OS);
    }
    for (i = 0U; i < ET_N_B; i++) {
        memset(g_dst, 0, ET_BYTES);
        if ((myDMA_Copy(&g_m2m, g_dst, g_src, ET_BYTES, 100U) == MYDMA_OK) &&
            (memcmp(g_dst, g_src, ET_BYTES) == 0)) {
            a_ok++;
        }
    }
    for (i = 0U; (i < 1000U) && (et_b_running != 0U); i++) { vTaskDelay(pdMS_TO_TICKS(1)); }
    vTaskDelay(pdMS_TO_TICKS(2));         /* cho task Idle giai phong bo nho cua task B */

    printf("  (task A: %lu/%lu dung, task B: %lu/%lu dung)\r\n",
           (unsigned long)a_ok, (unsigned long)ET_N_B,
           (unsigned long)et_b_ok, (unsigned long)ET_N_B);
    pass = (a_ok == ET_N_B) && (et_b_ok == ET_N_B) && (et_b_running == 0U);
    return et_report(name, pass, MYDMA_OK);
}

static int err_tests(void)
{
    myDMA_Status_t st, st2;
    myDMA_Config_t c;
    int pass, all = 1;
    uint32_t i, m_ok;
    UBaseType_t prio_a = uxTaskPriorityGet(NULL);

    printf("\r\n=== myDMA: kiem thu duong loi ===\r\n");

    /* T1: Copy_IT + callback */
    memset(g_dst, 0, 1024U);
    et_cb_count = 0U; et_cb_status = MYDMA_ERR_PARAM;
    st = myDMA_Copy_IT(&g_m2m, g_dst, g_src, 1024U, 100U, et_cb, NULL);
    et_wait_idle();
    pass = (st == MYDMA_OK) && (et_cb_count == 1U) && (et_cb_status == MYDMA_OK) &&
           (memcmp(g_dst, g_src, 1024U) == 0) &&
           (myDMA_Copy(&g_m2m, g_dst, g_src, 64U, 100U) == MYDMA_OK);   /* khoa da nha */
    all &= et_report("T1 Copy_IT: callback, du lieu, nha khoa", pass, st);

    /* T2: nguon la flash */
    memset(g_dst, 0, 1024U);
    st = myDMA_Copy(&g_m2m, g_dst, (const void *)0x08000000U, 1024U, 100U);
    pass = (st == MYDMA_OK) && (memcmp(g_dst, (const void *)0x08000000U, 1024U) == 0);
    all &= et_report("T2 Nguon la flash", pass, st);

    /* T3: dia chi le, do dai le -> do rong 1 byte; kiem tra khong ghi tran */
    memset(g_dst, 0xAA, 1100U);
    st = myDMA_Copy(&g_m2m, g_dst + 1, g_src + 3, 1001U, 100U);
    pass = (st == MYDMA_OK) && (memcmp(g_dst + 1, g_src + 3, 1001U) == 0) &&
           (g_dst[0] == 0xAAU) && (g_dst[1002] == 0xAAU);
    all &= et_report("T3 Dia chi le, do dai le (1 byte)", pass, st);

    /* T4: CCM va dich flash bi tu choi */
    st = myDMA_Copy(&g_m2m, (void *)0x10000000U, g_src, 64U, 100U);
    pass = (st == MYDMA_ERR_ADDR);
    st = myDMA_Copy(&g_m2m, g_dst, (const void *)0x10000100U, 64U, 100U);
    pass = pass && (st == MYDMA_ERR_ADDR);
    st = myDMA_Copy(&g_m2m, (void *)0x08004000U, g_src, 64U, 100U);
    pass = pass && (st == MYDMA_ERR_ADDR);
    pass = pass && (myDMA_GetState(&g_m2m) == MYDMA_STATE_IDLE);
    all &= et_report("T4 Tu choi CCM / dich la flash", pass, st);

    /* T5: het gio (timeout 0 ms, copy 16 KB mat ~0.14 ms) */
    st = myDMA_Copy(&g_m2m, g_dst, g_src, BUF_BYTES, 0U);
    pass = (st == MYDMA_ERR_TIMEOUT) && (myDMA_GetState(&g_m2m) == MYDMA_STATE_IDLE);
    pass = pass && et_copy_ok();
    all &= et_report("T5 Het gio -> ERR_TIMEOUT, copy sau van dung", pass, st);

    /* T6: Abort giua chung mot Copy_IT 16 KB */
    et_cb_count = 0U; et_cb_status = MYDMA_OK;
    st = myDMA_Copy_IT(&g_m2m, g_dst, g_src, BUF_BYTES, 100U, et_cb, NULL);
    (void)myDMA_Abort(&g_m2m);
    et_wait_idle();
    pass = (st == MYDMA_OK) && (et_cb_count == 1U) && (et_cb_status == MYDMA_ERR_XFER) &&
           (myDMA_GetState(&g_m2m) == MYDMA_STATE_IDLE);
    pass = pass && et_copy_ok();
    all &= et_report("T6 Abort -> callback ERR_XFER, copy sau dung", pass, et_cb_status);

    /* T7: hai task cung dung g_m2m, ba muc uu tien cho task B */
    all &= et_contend("T7a Hai task, cung muc uu tien", prio_a);
    all &= et_contend("T7b Task B uu tien cao hon", prio_a + 1U);
    all &= et_contend("T7c Task B uu tien thap hon", (prio_a > 1U) ? (prio_a - 1U) : 1U);

    /* T8: stream dang ban -> ERR_BUSY; giao dich dau van xong dung */
    memset(g_dst, 0, BUF_BYTES);
    et_cb_count = 0U; et_cb_status = MYDMA_ERR_PARAM;
    st  = myDMA_Copy_IT(&g_m2m, g_dst, g_src, BUF_BYTES, 100U, et_cb, NULL);
    st2 = myDMA_Copy(&g_m2m, g_rx, g_src, 64U, 0U);
    et_wait_idle();
    pass = (st == MYDMA_OK) && (st2 == MYDMA_ERR_BUSY) && (et_cb_count == 1U) &&
           (et_cb_status == MYDMA_OK) && (memcmp(g_dst, g_src, BUF_BYTES) == 0);
    all &= et_report("T8 Stream dang ban -> ERR_BUSY", pass, st2);

    /* T9: tham so sai -> ERR_PARAM, khong giu khoa */
    pass = 1;
    st = myDMA_Copy(&g_m2m, NULL, g_src, 64U, 100U);          pass &= (st == MYDMA_ERR_PARAM);
    st = myDMA_Copy(&g_m2m, g_dst, NULL, 64U, 100U);          pass &= (st == MYDMA_ERR_PARAM);
    st = myDMA_Copy(&g_m2m, g_dst, g_src, 0U, 100U);          pass &= (st == MYDMA_ERR_PARAM);
    st = myDMA_Copy(NULL, g_dst, g_src, 64U, 100U);           pass &= (st == MYDMA_ERR_PARAM);
    st = myDMA_Copy(&g_spi_rx, g_dst, g_src, 64U, 100U);      pass &= (st == MYDMA_ERR_PARAM);
    st = myDMA_Copy_IT(&g_m2m, g_dst, g_src, 64U, 100U, NULL, NULL);
    pass &= (st == MYDMA_ERR_PARAM);
    pass = pass && (myDMA_GetState(&g_m2m) == MYDMA_STATE_IDLE) && et_copy_ok();
    all &= et_report("T9 Tham so sai -> ERR_PARAM", pass, st);

    /* T10: Abort khi khong co giao dich */
    et_cb_count = 0U;
    st = myDMA_Abort(&g_m2m);
    pass = (st == MYDMA_OK) && (et_cb_count == 0U) &&
           (myDMA_GetState(&g_m2m) == MYDMA_STATE_IDLE) && et_copy_ok();
    all &= et_report("T10 Abort khi ranh -> OK, khong callback", pass, st);

    /* T11: DeInit roi dung lai, sau do Init lai */
    if (et_b_running != 0U) {
        all &= et_report("T11 DeInit / Init lai (bo qua: task B con chay)", 0, MYDMA_ERR_BUSY);
    } else {
        st = myDMA_DeInit(&g_m2m);
        pass = (st == MYDMA_OK) && (myDMA_GetState(&g_m2m) == MYDMA_STATE_RESET);
        st = myDMA_Copy(&g_m2m, g_dst, g_src, 64U, 100U);  pass = pass && (st == MYDMA_ERR_PARAM);
        st = myDMA_Abort(&g_m2m);                          pass = pass && (st == MYDMA_ERR_PARAM);
        m2m_cfg(&c);
        st = myDMA_Init(&g_m2m, &c);
        pass = pass && (st == MYDMA_OK) && et_copy_ok();
        all &= et_report("T11 DeInit -> tu choi, Init lai -> chay dung", pass, st);
    }

    /* T12: Init sai cau hinh tren handle nhap (DMA2 Stream0 khong dung) */
    pass = 1;
    m2m_cfg(&c); c.stream = DMA2_Stream0; c.irqn = DMA2_Stream0_IRQn;
    c.channel = 8U;
    st = myDMA_Init(&et_tmp, &c);                  pass &= (st == MYDMA_ERR_PARAM);
    m2m_cfg(&c); c.stream = DMA1_Stream0; c.irqn = DMA1_Stream0_IRQn;   /* M2M tren DMA1 */
    st = myDMA_Init(&et_tmp, &c);                  pass &= (st == MYDMA_ERR_PARAM);
    m2m_cfg(&c); c.stream = DMA2_Stream0; c.irqn = DMA2_Stream0_IRQn;
    c.irq_prio = 2U;                               /* cao hon nguong syscall cua FreeRTOS */
    st = myDMA_Init(&et_tmp, &c);                  pass &= (st == MYDMA_ERR_PARAM);
    m2m_cfg(&c); c.stream = DMA2_Stream0; c.irqn = DMA2_Stream0_IRQn;
    c.priority = 4U;
    st = myDMA_Init(&et_tmp, &c);                  pass &= (st == MYDMA_ERR_PARAM);
    if (myDMA_GetState(&et_tmp) != MYDMA_STATE_RESET) {   /* lo Init nham thanh cong */
        (void)myDMA_DeInit(&et_tmp);
        pass = 0;
    }
    all &= et_report("T12 Init sai cau hinh -> ERR_PARAM", pass, st);

    /* T13: ngoai vi sai tham so / dia chi */
    pass = 1;
    st = myDMA_Periph_Start(&g_spi_rx, &SPI1->DR, (void *)0x10000000U, 16U, 100U, NULL, NULL);
    pass &= (st == MYDMA_ERR_ADDR);                                   /* CCM */
    st = myDMA_Periph_Start(&g_spi_rx, &SPI1->DR, (void *)0x08000000U, 16U, 100U, NULL, NULL);
    pass &= (st == MYDMA_ERR_ADDR);                                   /* P2M vao flash */
    st = myDMA_Periph_Start(&g_spi_rx, &SPI1->DR, g_rx, 65536U, 100U, NULL, NULL);
    pass &= (st == MYDMA_ERR_PARAM);                                  /* > 65535 phan tu */
    st = myDMA_Periph_Start(&g_m2m, &SPI1->DR, g_rx, 16U, 100U, NULL, NULL);
    pass &= (st == MYDMA_ERR_PARAM);                                  /* handle M2M */
    st = myDMA_Periph_Wait(&g_spi_rx, 10U);
    pass &= (st == MYDMA_ERR_PARAM);                                  /* chua Start */
    pass = pass && (myDMA_GetState(&g_spi_rx) == MYDMA_STATE_IDLE);
    all &= et_report("T13 Ngoai vi sai tham so / dia chi", pass, st);

    /* T14: ngoai vi het gio (SPI tat nen khong co yeu cau DMA) */
    st = myDMA_Periph_Start(&g_spi_rx, &SPI1->DR, g_rx, 16U, 100U, NULL, NULL);
    pass = (st == MYDMA_OK);
    st = myDMA_Periph_Wait(&g_spi_rx, 10U);
    pass = pass && (st == MYDMA_ERR_TIMEOUT) && (myDMA_GetState(&g_spi_rx) == MYDMA_STATE_IDLE);
    memset(g_rx, 0, 256U);
    pass = pass && (spi1_dma_xfer(g_src, g_rx, 256U) == MYDMA_OK) &&
           (memcmp(g_rx, g_src, 256U) == 0);
    all &= et_report("T14 Ngoai vi het gio, SPI sau van chay", pass, st);

    /* T15: M2M (Stream1) chay trong luc SPI DMA (Stream2/3) truyen 4 KB (~6 ms) */
    if (et_b_running != 0U) {
        all &= et_report("T15 DMA song song (bo qua: task B con chay)", 0, MYDMA_ERR_BUSY);
    } else {
        uint32_t overlap = 0U;
        m_ok = 0U;
        memset(g_rx, 0, ET_BYTES);
        st = spi1_dma_begin(g_src, g_rx, ET_BYTES);
        if (st == MYDMA_OK) {
            for (i = 0U; i < 5U; i++) {
                memset(g_dst, 0, BUF_BYTES);
                if ((myDMA_Copy(&g_m2m, g_dst, g_src, BUF_BYTES, 100U) == MYDMA_OK) &&
                    (memcmp(g_dst, g_src, BUF_BYTES) == 0)) {
                    m_ok++;
                }
                if ((i == 0U) && (myDMA_GetState(&g_spi_rx) == MYDMA_STATE_BUSY)) {
                    overlap = 1U;         /* SPI van dang chay sau lan copy dau */
                }
            }
            st = spi1_dma_end();
        }
        printf("  (M2M: %lu/5 dung, chay chong voi SPI: %s)\r\n",
               (unsigned long)m_ok, overlap ? "co" : "khong");
        pass = (st == MYDMA_OK) && (m_ok == 5U) && (overlap == 1U) &&
               (memcmp(g_rx, g_src, ET_BYTES) == 0);
        all &= et_report("T15 DMA song song M2M + SPI", pass, st);
    }

    printf("KIEM THU DUONG LOI: %s\r\n", all ? "TAT CA DAT" : "CO MUC KHONG DAT");
    return all;
}

/* ---------------- Task demo ---------------- */
void myDMA_DemoTask(void *arg)
{
    myDMA_Config_t c;
    uint32_t i, round = 0U, fail_rounds = 0U;
    myDMA_Status_t st;
    (void)arg;

    dwt_init();
    spi1_init();

    /* DMA2 Stream1: bo nho -> bo nho */
    m2m_cfg(&c);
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

        round++;
        printf("\r\n######## VONG %lu ########\r\n", (unsigned long)round);

        if (!err_tests()) { all_ok = 0; }   /* kiem thu duong loi, chay moi vong cung bang */

        printf("\r\n=== myDMA: do M2M va SPI loopback (min cua %lu lan, HCLK %lu MHz) ===\r\n",
               (unsigned long)REPS, (unsigned long)CPU_MHZ);
        printf("  byte | DMA(cy) | memcpy  | loop32  | memcpy/DMA | SPI(us)  | kq\r\n");

        for (k = 0U; k < N_SIZES; k++) {
            if (!measure_size(k_sizes[k])) { all_ok = 0; }
        }
        printf("TONG KET: %s\r\n", all_ok ? "TAT CA DUNG" : "CO LOI");

        /* Kiem thu do ben: heap trong khong giam dan va stack con du nghia la khong ro ri */
        if (!all_ok) { fail_rounds++; }
        printf("DO BEN: vong %lu | %lu s | vong loi %lu | heap trong %lu B (min %lu B)"
               " | stack task con %lu tu\r\n",
               (unsigned long)round,
               (unsigned long)(xTaskGetTickCount() / configTICK_RATE_HZ),
               (unsigned long)fail_rounds,
               (unsigned long)xPortGetFreeHeapSize(),
               (unsigned long)xPortGetMinimumEverFreeHeapSize(),
               (unsigned long)uxTaskGetStackHighWaterMark(NULL));

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
