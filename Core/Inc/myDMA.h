/**
 * myDMA.h - Thu vien DMA muc thanh ghi (register-level) cho STM32F407 duoi FreeRTOS.
 *
 * - Khong goi bat ky ham HAL_DMA_* nao; chi dung dinh nghia thanh ghi CMSIS
 *   (stm32f4xx.h) va FreeRTOS.
 * - Ba che do: bo nho -> bo nho (chi DMA2), ngoai vi -> bo nho, bo nho -> ngoai vi.
 * - Moi handle quan ly mot stream. Truy cap an toan giua cac task nho semaphore.
 *
 * Luu y quan trong (RM0090, chuong 10):
 *  - Bo nho -> bo nho chi co tren DMA2; che do nay khong cho phep circular va direct.
 *  - NDTR toi da 65535 phan tu; thu vien tu chia khoi khi lon hon.
 *  - CCM RAM (0x10000000) khong truy cap duoc bang DMA.
 *  - Muc uu tien ngat phai >= configMAX_SYSCALL_INTERRUPT_PRIORITY (so lon hon = thap hon).
 *
 * Da chay thu tren board DevEBox STM32F407VET6 (xem app_example.c): copy M2M va
 *   SPI1 DMA noi vong deu dung du lieu; 15 kiem thu duong loi (het gio, Abort,
 *   hai task tranh nhau, callback, tu choi CCM, ERR_BUSY, DeInit/Init, ngoai vi
 *   het gio, DMA song song) deu dat.
 */
#ifndef MYDMA_H
#define MYDMA_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

typedef enum {
    MYDMA_OK = 0,
    MYDMA_ERR_PARAM,     /* tham so sai                               */
    MYDMA_ERR_ADDR,      /* dia chi khong DMA duoc (vd CCM RAM)       */
    MYDMA_ERR_BUSY,      /* khong lay duoc khoa trong thoi gian cho   */
    MYDMA_ERR_TIMEOUT,   /* qua thoi gian cho, da dung stream         */
    MYDMA_ERR_XFER,      /* loi truyen / loi FIFO / khong tat duoc stream */
    MYDMA_ERR_OS         /* khong tao duoc semaphore                  */
} myDMA_Status_t;

typedef enum {
    MYDMA_STATE_RESET = 0,
    MYDMA_STATE_IDLE,
    MYDMA_STATE_BUSY
} myDMA_State_t;

typedef enum {
    MYDMA_MODE_M2M = 0,  /* bo nho -> bo nho (chi DMA2)  */
    MYDMA_MODE_P2M,      /* ngoai vi -> bo nho           */
    MYDMA_MODE_M2P       /* bo nho -> ngoai vi           */
} myDMA_Mode_t;

typedef void (*myDMA_Callback_t)(void *arg, myDMA_Status_t status);

typedef struct {
    DMA_Stream_TypeDef *stream;  /* DMA1_StreamX hoac DMA2_StreamX                  */
    IRQn_Type           irqn;    /* DMAx_StreamX_IRQn tuong ung                     */
    myDMA_Mode_t        mode;
    uint8_t             channel;     /* 0..7, chon theo bang request (bo qua voi M2M) */
    uint8_t             width_bytes; /* 1/2/4: do rong du lieu ngoai vi (P2M/M2P)     */
    uint8_t             priority;    /* 0..3: muc uu tien stream (0 thap nhat)        */
    uint8_t             irq_prio;    /* muc uu tien NVIC                              */
} myDMA_Config_t;

typedef struct {
    myDMA_Config_t        cfg;
    DMA_TypeDef          *dma;
    volatile uint32_t    *isr;      /* LISR hoac HISR  */
    volatile uint32_t    *ifcr;     /* LIFCR hoac HIFCR */
    uint8_t               shift;    /* vi tri cac co cua stream trong ISR */
    SemaphoreHandle_t     lock;     /* khoa quyen su dung stream          */
    SemaphoreHandle_t     done;     /* bao hoan thanh (che do cho)        */
    volatile myDMA_State_t  state;
    volatile myDMA_Status_t result;
    volatile uint8_t      async;    /* 1: giai phong khoa trong ISR       */
    volatile uint8_t      sync_pending; /* 1: da start, dang cho myDMA_Periph_Wait */
    uint32_t              src, dst;       /* dia chi ke tiep (M2M)        */
    uint32_t              periph_addr, mem_addr; /* P2M/M2P               */
    uint32_t              remaining_items;
    uint8_t               width;          /* byte moi phan tu             */
    myDMA_Callback_t      cb;
    void                 *cb_arg;
} myDMA_Handle_t;

/* Khoi tao handle: bat clock DMA, cau hinh NVIC, tao semaphore. */
myDMA_Status_t myDMA_Init(myDMA_Handle_t *h, const myDMA_Config_t *cfg);
myDMA_Status_t myDMA_DeInit(myDMA_Handle_t *h);

/* Bo nho -> bo nho, cho den khi xong (chan task goi). Chi voi mode M2M. */
myDMA_Status_t myDMA_Copy(myDMA_Handle_t *h, void *dst, const void *src,
                          size_t bytes, uint32_t timeout_ms);

/* Bo nho -> bo nho khong chan: xong thi goi cb trong ngat. Khoa duoc nha trong ISR. */
myDMA_Status_t myDMA_Copy_IT(myDMA_Handle_t *h, void *dst, const void *src,
                             size_t bytes, uint32_t lock_timeout_ms,
                             myDMA_Callback_t cb, void *arg);

/* Ngoai vi <-> bo nho (mode P2M/M2P), toi da 65535 phan tu moi lan.
 * - cb == NULL : goi myDMA_Periph_Wait() de cho xong va nha khoa.
 * - cb != NULL : khong chan, cb duoc goi trong ngat, khoa duoc nha trong ISR. */
myDMA_Status_t myDMA_Periph_Start(myDMA_Handle_t *h, volatile void *periph_reg,
                                  void *mem, uint32_t items, uint32_t lock_timeout_ms,
                                  myDMA_Callback_t cb, void *arg);
myDMA_Status_t myDMA_Periph_Wait(myDMA_Handle_t *h, uint32_t timeout_ms);

/* Dung ngay giao dich dang chay. */
myDMA_Status_t myDMA_Abort(myDMA_Handle_t *h);

myDMA_State_t  myDMA_GetState(const myDMA_Handle_t *h);

/* Goi tu DMAx_StreamX_IRQHandler tuong ung. */
void myDMA_IRQHandler(myDMA_Handle_t *h);

#ifdef __cplusplus
}
#endif

#endif /* MYDMA_H */
