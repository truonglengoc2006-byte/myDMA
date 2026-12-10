/**
 * myDMA.c - Thu vien DMA muc thanh ghi cho STM32F407 duoi FreeRTOS.
 * Khong dung HAL_DMA_*. Tham chieu: RM0090 chuong 10 (DMA), muc 2.3 (ban do bo nho).
 */
#include "myDMA.h"
#include <string.h>

/* ---------------- Bit thanh ghi DMA_SxCR (RM0090, trang 330) ---------------- */
#define CR_EN          (1U << 0)
#define CR_DMEIE       (1U << 1)
#define CR_TEIE        (1U << 2)
#define CR_TCIE        (1U << 4)
#define CR_DIR_SHIFT   6U      /* 00: P->M, 01: M->P, 10: M->M */
#define CR_PINC        (1U << 9)
#define CR_MINC        (1U << 10)
#define CR_PSIZE_SHIFT 11U
#define CR_MSIZE_SHIFT 13U
#define CR_PL_SHIFT    16U
#define CR_CHSEL_SHIFT 25U

/* ---------------- Bit thanh ghi DMA_SxFCR (trang 335) ---------------- */
#define FCR_FTH_FULL   (3U << 0)
#define FCR_DMDIS      (1U << 2)
#define FCR_FEIE       (1U << 7)

/* ---------------- Co trang thai cua mot stream (dich ve bit 0) ---------------- */
#define FLG_FE   (1U << 0)
#define FLG_DME  (1U << 2)
#define FLG_TE   (1U << 3)
#define FLG_HT   (1U << 4)
#define FLG_TC   (1U << 5)
#define FLG_ALL  (FLG_FE | FLG_DME | FLG_TE | FLG_HT | FLG_TC)

#define NDTR_MAX        65535U
#define DISABLE_SPINS   200000U

/* ---------------- Vung bo nho DMA duoc (F407, RM0090 trang 64-68) ---------------- */
#define SRAM_LO    0x20000000U   /* SRAM1 112KB + SRAM2 16KB lien tiep */
#define SRAM_HI    0x20020000U
#define FLASH_LO   0x08000000U
#define FLASH_HI   0x08100000U
#define CCM_LO     0x10000000U   /* CCM: DMA khong truy cap duoc */
#define CCM_HI     0x10010000U

static int in_range(uint32_t addr, uint32_t len, uint32_t lo, uint32_t hi)
{
    return (addr >= lo) && (len <= (hi - lo)) && (addr <= (hi - len));
}

static int is_sram(uint32_t a, uint32_t n)  { return in_range(a, n, SRAM_LO, SRAM_HI); }
static int is_flash(uint32_t a, uint32_t n) { return in_range(a, n, FLASH_LO, FLASH_HI); }
static int touches_ccm(uint32_t a, uint32_t n)
{
    uint32_t end = a + n;               /* n = 0 duoc loai tu truoc */
    return (a < CCM_HI) && (end > CCM_LO);
}

/* ---------------- Ham noi bo ---------------- */

static uint32_t width_code(uint8_t w) { return (w == 4U) ? 2U : ((w == 2U) ? 1U : 0U); }

/* Tat stream va cho EN ve 0 (RM0090 trang 324: phai cho truoc khi cau hinh lai). */
static myDMA_Status_t stream_disable_wait(DMA_Stream_TypeDef *s)
{
    uint32_t spins = DISABLE_SPINS;
    s->CR &= ~CR_EN;
    while ((s->CR & CR_EN) != 0U) {
        if (--spins == 0U) { return MYDMA_ERR_XFER; }
    }
    return MYDMA_OK;
}

static void clear_flags(const myDMA_Handle_t *h)
{
    *h->ifcr = FLG_ALL << h->shift;   /* ghi 1 vao CxIF de xoa co */
}

static void hw_stop(myDMA_Handle_t *h)
{
    (void)stream_disable_wait(h->cfg.stream);
    clear_flags(h);
    NVIC_ClearPendingIRQ(h->cfg.irqn);
}

static myDMA_Status_t start_chunk(myDMA_Handle_t *h)
{
    DMA_Stream_TypeDef *s = h->cfg.stream;
    uint32_t items = (h->remaining_items > NDTR_MAX) ? NDTR_MAX : h->remaining_items;

    if (stream_disable_wait(s) != MYDMA_OK) { return MYDMA_ERR_XFER; }
    clear_flags(h);

    if (h->cfg.mode == MYDMA_MODE_M2M) {
        /* Che do M2M: PAR la nguon, M0AR la dich (RM0090 trang 313). */
        uint32_t bytes = items * (uint32_t)h->width;
        s->PAR  = h->src;
        s->M0AR = h->dst;
        h->src += bytes;
        h->dst += bytes;
    } else {
        s->PAR  = h->periph_addr;
        s->M0AR = h->mem_addr;
    }
    s->NDTR = items;
    h->remaining_items -= items;

    __DSB();
    s->CR |= CR_EN;
    return MYDMA_OK;
}

/* Ket thuc giao dich trong ISR; tra ve woken de yield. */
static BaseType_t finish_from_isr(myDMA_Handle_t *h, myDMA_Status_t st)
{
    BaseType_t woken = pdFALSE;
    h->result = st;
    h->state  = MYDMA_STATE_IDLE;
    if (h->async != 0U) {
        myDMA_Callback_t cb = h->cb;
        void *arg = h->cb_arg;
        if (cb != NULL) { cb(arg, st); }
        (void)xSemaphoreGiveFromISR(h->lock, &woken);
    } else {
        (void)xSemaphoreGiveFromISR(h->done, &woken);
    }
    return woken;
}

/* Cho semaphore done; neu het gio thi dung stream. */
static myDMA_Status_t wait_done(myDMA_Handle_t *h, uint32_t timeout_ms)
{
    if (xSemaphoreTake(h->done, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        return h->result;
    }
    taskENTER_CRITICAL();
    if (h->state == MYDMA_STATE_BUSY) {   /* ISR chua kip xong */
        hw_stop(h);
        h->state  = MYDMA_STATE_IDLE;
        h->result = MYDMA_ERR_TIMEOUT;
    }
    taskEXIT_CRITICAL();
    (void)xSemaphoreTake(h->done, 0);     /* xoa done neu ISR vua kip give */
    return h->result;
}

static myDMA_Status_t take_lock(myDMA_Handle_t *h, uint32_t timeout_ms)
{
    if (xSemaphoreTake(h->lock, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return MYDMA_ERR_BUSY;
    }
    return MYDMA_OK;
}

/* Cau hinh CR/FCR cho M2M. Stream phai dang tat. */
static void program_m2m(myDMA_Handle_t *h)
{
    DMA_Stream_TypeDef *s = h->cfg.stream;
    uint32_t wc = width_code(h->width);

    s->CR = ((uint32_t)h->cfg.priority << CR_PL_SHIFT)
          | (wc << CR_MSIZE_SHIFT) | (wc << CR_PSIZE_SHIFT)
          | CR_MINC | CR_PINC
          | (2U << CR_DIR_SHIFT)
          | CR_TCIE | CR_TEIE | CR_DMEIE;
    /* M2M bat buoc dung FIFO (tat direct mode). */
    s->FCR = FCR_DMDIS | FCR_FTH_FULL | FCR_FEIE;
}

static void program_periph(myDMA_Handle_t *h)
{
    DMA_Stream_TypeDef *s = h->cfg.stream;
    uint32_t wc  = width_code(h->width);
    uint32_t dir = (h->cfg.mode == MYDMA_MODE_M2P) ? 1U : 0U;

    s->CR = ((uint32_t)h->cfg.channel << CR_CHSEL_SHIFT)
          | ((uint32_t)h->cfg.priority << CR_PL_SHIFT)
          | (wc << CR_MSIZE_SHIFT) | (wc << CR_PSIZE_SHIFT)
          | CR_MINC
          | (dir << CR_DIR_SHIFT)
          | CR_TCIE | CR_TEIE | CR_DMEIE;
    s->FCR = 0U;   /* direct mode */
}

/* ---------------- Khoi tao ---------------- */

myDMA_Status_t myDMA_Init(myDMA_Handle_t *h, const myDMA_Config_t *cfg)
{
    static const uint8_t shift_tab[4] = { 0U, 6U, 16U, 22U };
    uint32_t base, idx;

    if ((h == NULL) || (cfg == NULL) || (cfg->stream == NULL)) { return MYDMA_ERR_PARAM; }
    if ((cfg->channel > 7U) || (cfg->priority > 3U)) { return MYDMA_ERR_PARAM; }
    if (cfg->mode > MYDMA_MODE_M2P) { return MYDMA_ERR_PARAM; }

#ifdef configMAX_SYSCALL_INTERRUPT_PRIORITY
    if (cfg->irq_prio < (uint8_t)(configMAX_SYSCALL_INTERRUPT_PRIORITY >> (8U - __NVIC_PRIO_BITS))) {
        return MYDMA_ERR_PARAM;   /* ISR goi API FreeRTOS: phai thap hon nguong */
    }
#endif

    memset(h, 0, sizeof(*h));
    h->cfg = *cfg;

    /* Xac dinh DMA1 hay DMA2 va chi so stream tu dia chi. */
    if (((uint32_t)cfg->stream >= (uint32_t)DMA2_Stream0) &&
        ((uint32_t)cfg->stream <= (uint32_t)DMA2_Stream7)) {
        h->dma = DMA2;
        base = (uint32_t)DMA2_Stream0;
    } else if (((uint32_t)cfg->stream >= (uint32_t)DMA1_Stream0) &&
               ((uint32_t)cfg->stream <= (uint32_t)DMA1_Stream7)) {
        h->dma = DMA1;
        base = (uint32_t)DMA1_Stream0;
    } else {
        return MYDMA_ERR_PARAM;
    }
    if ((((uint32_t)cfg->stream - base) % sizeof(DMA_Stream_TypeDef)) != 0U) {
        return MYDMA_ERR_PARAM;
    }
    idx = ((uint32_t)cfg->stream - base) / sizeof(DMA_Stream_TypeDef);

    if (cfg->mode == MYDMA_MODE_M2M) {
        if (h->dma != DMA2) { return MYDMA_ERR_PARAM; }   /* chi DMA2 co M2M */
        h->width = 1U;
    } else {
        if ((cfg->width_bytes != 1U) && (cfg->width_bytes != 2U) && (cfg->width_bytes != 4U)) {
            return MYDMA_ERR_PARAM;
        }
        h->width = cfg->width_bytes;
    }

    h->shift = shift_tab[idx & 3U];
    h->isr   = (idx < 4U) ? &h->dma->LISR  : &h->dma->HISR;
    h->ifcr  = (idx < 4U) ? &h->dma->LIFCR : &h->dma->HIFCR;

    /* Bat clock DMA, doc lai de bao dam da bat (RM0090: tre sau khi bat clock). */
    if (h->dma == DMA2) { RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN; }
    else                { RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN; }
    (void)RCC->AHB1ENR;

    h->lock = xSemaphoreCreateBinary();
    h->done = xSemaphoreCreateBinary();
    if ((h->lock == NULL) || (h->done == NULL)) {
        if (h->lock != NULL) { vSemaphoreDelete(h->lock); }
        if (h->done != NULL) { vSemaphoreDelete(h->done); }
        h->lock = NULL; h->done = NULL;
        return MYDMA_ERR_OS;
    }
    (void)xSemaphoreGive(h->lock);        /* khoa ban dau o trang thai ranh */

    if (stream_disable_wait(h->cfg.stream) != MYDMA_OK) { return MYDMA_ERR_XFER; }
    clear_flags(h);

    NVIC_SetPriority(cfg->irqn, cfg->irq_prio);
    NVIC_ClearPendingIRQ(cfg->irqn);
    NVIC_EnableIRQ(cfg->irqn);

    h->state = MYDMA_STATE_IDLE;
    return MYDMA_OK;
}

myDMA_Status_t myDMA_DeInit(myDMA_Handle_t *h)
{
    if ((h == NULL) || (h->state == MYDMA_STATE_RESET)) { return MYDMA_ERR_PARAM; }
    NVIC_DisableIRQ(h->cfg.irqn);
    hw_stop(h);
    h->cfg.stream->CR   = 0U;
    h->cfg.stream->FCR  = 0x21U;      /* gia tri reset cua FCR */
    if (h->lock != NULL) { vSemaphoreDelete(h->lock); }
    if (h->done != NULL) { vSemaphoreDelete(h->done); }
    h->lock = NULL;
    h->done = NULL;
    h->state = MYDMA_STATE_RESET;
    return MYDMA_OK;
}

/* ---------------- Bo nho -> bo nho ---------------- */

/* Kiem tra tham so + dia chi cho M2M, chon do rong lon nhat hop le. */
static myDMA_Status_t m2m_check(const myDMA_Handle_t *h, const void *dst,
                                const void *src, size_t bytes, uint8_t *width)
{
    uint32_t d = (uint32_t)dst, s = (uint32_t)src, n = (uint32_t)bytes;
    uint32_t any;

    if ((h == NULL) || (h->state == MYDMA_STATE_RESET) || (h->cfg.mode != MYDMA_MODE_M2M)) {
        return MYDMA_ERR_PARAM;
    }
    if ((dst == NULL) || (src == NULL) || (bytes == 0U) || (bytes > 0x7FFFFFFFU)) {
        return MYDMA_ERR_PARAM;
    }
    if (touches_ccm(d, n) || touches_ccm(s, n)) { return MYDMA_ERR_ADDR; }
    if (!is_sram(d, n)) { return MYDMA_ERR_ADDR; }                 /* dich phai la SRAM */
    if (!is_sram(s, n) && !is_flash(s, n)) { return MYDMA_ERR_ADDR; }

    any = d | s | n;
    if ((any & 3U) == 0U)      { *width = 4U; }
    else if ((any & 1U) == 0U) { *width = 2U; }
    else                         { *width = 1U; }
    return MYDMA_OK;
}

static myDMA_Status_t m2m_begin(myDMA_Handle_t *h, void *dst, const void *src,
                                size_t bytes, uint8_t width, uint8_t async,
                                myDMA_Callback_t cb, void *arg)
{
    myDMA_Status_t st;

    h->width           = width;
    h->src             = (uint32_t)src;
    h->dst             = (uint32_t)dst;
    h->remaining_items = (uint32_t)bytes / (uint32_t)width;
    h->async           = async;
    h->cb              = cb;
    h->cb_arg          = arg;
    h->result          = MYDMA_OK;

    if (stream_disable_wait(h->cfg.stream) != MYDMA_OK) { return MYDMA_ERR_XFER; }
    clear_flags(h);
    program_m2m(h);

    h->state = MYDMA_STATE_BUSY;
    st = start_chunk(h);
    if (st != MYDMA_OK) { h->state = MYDMA_STATE_IDLE; }
    return st;
}

myDMA_Status_t myDMA_Copy(myDMA_Handle_t *h, void *dst, const void *src,
                          size_t bytes, uint32_t timeout_ms)
{
    uint8_t width = 1U;
    myDMA_Status_t st = m2m_check(h, dst, src, bytes, &width);
    if (st != MYDMA_OK) { return st; }

    st = take_lock(h, timeout_ms);
    if (st != MYDMA_OK) { return st; }

    (void)xSemaphoreTake(h->done, 0);   /* bao dam done rong */
    st = m2m_begin(h, dst, src, bytes, width, 0U, NULL, NULL);
    if (st == MYDMA_OK) {
        st = wait_done(h, timeout_ms);
    }
    (void)xSemaphoreGive(h->lock);
    return st;
}

myDMA_Status_t myDMA_Copy_IT(myDMA_Handle_t *h, void *dst, const void *src,
                             size_t bytes, uint32_t lock_timeout_ms,
                             myDMA_Callback_t cb, void *arg)
{
    uint8_t width = 1U;
    myDMA_Status_t st = m2m_check(h, dst, src, bytes, &width);
    if (st != MYDMA_OK) { return st; }
    if (cb == NULL) { return MYDMA_ERR_PARAM; }

    st = take_lock(h, lock_timeout_ms);
    if (st != MYDMA_OK) { return st; }

    st = m2m_begin(h, dst, src, bytes, width, 1U, cb, arg);
    if (st != MYDMA_OK) { (void)xSemaphoreGive(h->lock); }   /* loi: nha khoa */
    return st;
}

/* ---------------- Ngoai vi <-> bo nho ---------------- */

myDMA_Status_t myDMA_Periph_Start(myDMA_Handle_t *h, volatile void *periph_reg,
                                  void *mem, uint32_t items, uint32_t lock_timeout_ms,
                                  myDMA_Callback_t cb, void *arg)
{
    myDMA_Status_t st;
    uint32_t bytes;

    if ((h == NULL) || (h->state == MYDMA_STATE_RESET) || (h->cfg.mode == MYDMA_MODE_M2M)) {
        return MYDMA_ERR_PARAM;
    }
    if ((periph_reg == NULL) || (mem == NULL) || (items == 0U) || (items > NDTR_MAX)) {
        return MYDMA_ERR_PARAM;
    }
    bytes = items * (uint32_t)h->width;
    if (touches_ccm((uint32_t)mem, bytes)) { return MYDMA_ERR_ADDR; }
    if (h->cfg.mode == MYDMA_MODE_P2M) {
        if (!is_sram((uint32_t)mem, bytes)) { return MYDMA_ERR_ADDR; }
    } else {
        if (!is_sram((uint32_t)mem, bytes) && !is_flash((uint32_t)mem, bytes)) {
            return MYDMA_ERR_ADDR;
        }
    }

    st = take_lock(h, lock_timeout_ms);
    if (st != MYDMA_OK) { return st; }

    (void)xSemaphoreTake(h->done, 0);
    h->periph_addr     = (uint32_t)periph_reg;
    h->mem_addr        = (uint32_t)mem;
    h->remaining_items = items;
    h->cb              = cb;
    h->cb_arg          = arg;
    h->async           = (cb != NULL) ? 1U : 0U;
    h->result          = MYDMA_OK;

    if (stream_disable_wait(h->cfg.stream) != MYDMA_OK) {
        (void)xSemaphoreGive(h->lock);
        return MYDMA_ERR_XFER;
    }
    clear_flags(h);
    program_periph(h);

    h->state = MYDMA_STATE_BUSY;
    st = start_chunk(h);
    if (st != MYDMA_OK) {
        h->state = MYDMA_STATE_IDLE;
        (void)xSemaphoreGive(h->lock);
        return st;
    }
    h->sync_pending = (cb == NULL) ? 1U : 0U;
    return MYDMA_OK;
}

myDMA_Status_t myDMA_Periph_Wait(myDMA_Handle_t *h, uint32_t timeout_ms)
{
    myDMA_Status_t st;
    if ((h == NULL) || (h->sync_pending == 0U)) { return MYDMA_ERR_PARAM; }
    st = wait_done(h, timeout_ms);
    h->sync_pending = 0U;
    (void)xSemaphoreGive(h->lock);
    return st;
}

/* ---------------- Dung / trang thai ---------------- */

myDMA_Status_t myDMA_Abort(myDMA_Handle_t *h)
{
    uint8_t busy, async;
    myDMA_Callback_t cb;
    void *arg;

    if ((h == NULL) || (h->state == MYDMA_STATE_RESET)) { return MYDMA_ERR_PARAM; }

    taskENTER_CRITICAL();
    busy = (h->state == MYDMA_STATE_BUSY) ? 1U : 0U;
    if (busy != 0U) {
        hw_stop(h);
        h->state  = MYDMA_STATE_IDLE;
        h->result = MYDMA_ERR_XFER;
    }
    async = h->async;
    cb    = h->cb;
    arg   = h->cb_arg;
    taskEXIT_CRITICAL();

    if (busy != 0U) {
        if (async != 0U) {
            if (cb != NULL) { cb(arg, MYDMA_ERR_XFER); }
            (void)xSemaphoreGive(h->lock);
        } else {
            (void)xSemaphoreGive(h->done);   /* danh thuc task dang cho */
        }
    }
    return MYDMA_OK;
}

myDMA_State_t myDMA_GetState(const myDMA_Handle_t *h)
{
    return (h == NULL) ? MYDMA_STATE_RESET : h->state;
}

/* ---------------- Xu ly ngat ---------------- */

void myDMA_IRQHandler(myDMA_Handle_t *h)
{
    BaseType_t woken = pdFALSE;
    uint32_t flags;

    if ((h == NULL) || (h->state != MYDMA_STATE_BUSY)) {
        if (h != NULL) { clear_flags(h); }   /* co thua sau abort */
        return;
    }

    flags = (*h->isr >> h->shift) & FLG_ALL;

    /* Loi truyen / loi direct mode; FIFO error chi xet voi M2M (che do FIFO). */
    if (((flags & (FLG_TE | FLG_DME)) != 0U) ||
        ((h->cfg.mode == MYDMA_MODE_M2M) && ((flags & FLG_FE) != 0U))) {
        (void)stream_disable_wait(h->cfg.stream);
        clear_flags(h);
        woken = finish_from_isr(h, MYDMA_ERR_XFER);
    } else if ((flags & FLG_TC) != 0U) {
        *h->ifcr = (FLG_TC | FLG_HT) << h->shift;
        if (h->remaining_items > 0U) {
            if (start_chunk(h) != MYDMA_OK) {
                woken = finish_from_isr(h, MYDMA_ERR_XFER);
            }
        } else {
            woken = finish_from_isr(h, MYDMA_OK);
        }
    } else {
        clear_flags(h);   /* HTIF hoac co khong dung toi */
    }

    portYIELD_FROM_ISR(woken);
}
