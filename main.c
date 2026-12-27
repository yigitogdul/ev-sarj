/* USER CODE BEGIN Header */
/**
 * Ev + arac sarji akim kontrolu
 * Kart: NUCLEO-F103RB
 *
 * 12 V adaptor -> ACS712 -> ev yukleri ve XL4015
 * XL4015 -> anahtar -> Li-Po pil
 *
 * PA0       toplam akim (ACS712)
 * PA1       pil gerilimi
 * PA4       sarj akimi (istege bagli ikinci ACS712)
 * PA5-PA7   X9C103S (CS, U/D, INC)
 * PB6, PB7  LCD (SCL, SDA)
 * PC13      mavi buton
 */
/* USER CODE END Header */

#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* ---- Ayarlar ---- */
/* 0: normal calisma
 * 1: sadece olcum
 * 2: pot testi, mavi buton potu 5 adim artirir. Pili cikar, tas direncle dene. */
#define RUN_MODE              0

/* X9C103S bagliysa 1 yap. 0 iken sarj akimi hesaplanir ama degistirilmez. */
#define USE_XPOT              0

/* Akim sinirlari, 12 V tarafi */
#define I_TOTAL_LIMIT_MA   1700  /* ev + sarj */
#define SARJ_MAX_MA         600  /* araca ayrilan en yuksek akim */
#define LIMIT_HYST_MA        60  /* sinirin bu kadar altinda sarji artir */

/* Pil tarafi, 1000 mAh pil icin */
#define I_CHG_MAX_MA        500
#define I_CHG_PRECHARGE_MA  100

/* Dijital pot (X9C103S) */
#define CHG_MA_PER_STEP      10  /* pot testinde olcup yaz */
#define XPOT_UP_INCREASES_CURRENT  1
#define XPOT_MAX_STEP        99

/* Akim sensoru (ACS712-05B) */
#define USE_CHG_SENSOR       0  /* PA4'te ikinci sensor varsa 1 */
#define ACS_SENS_MV_PER_A    185.0f  /* 20 A modul: 100, 30 A modul: 66 */
#define ACS_DIVIDER_RATIO    2.0f
#define ACS_ZERO_DEFAULT_MV  2500.0f
#define ACS_ZERO_TOL_MV      150.0f
#define ACS_DEADBAND_MA      25
#define I_FILTER_ALPHA       0.5f

/* Pil */
#define VBAT_DIVIDER_RATIO   2.0f /* olcum sapiyorsa: gercek_mV / LCD_mV * 2.0 */
#define VBAT_TAPER_START_MV  4100
#define VBAT_FULL_MV         4200
#define VBAT_OVP_MV          4250
#define VBAT_PRECHARGE_MV    3000
#define VBAT_MIN_MV          2500 /* altindaysa pil yok ya da bozuk, sarj etme */

/* Genel */
#define VIN_MV               12000.0f
#define XL_EFF               0.85f
#define VREF_MV              3300.0f
#define LCD_ADDR             0x27 /* ekran bos kalirsa 0x3F dene */
#define CONTROL_PERIOD_MS    200
#define LCD_PERIOD_MS        500
#define EVENT_SHOW_MS        5000  /* mesaj ekranda ne kadar kalsin */
#define EVENT_YAZI_MS        2000  /* once yazi, sonra rakam goster */

#define XPOT_PORT   GPIOA
#define XPOT_CS     GPIO_PIN_5
#define XPOT_UD     GPIO_PIN_6
#define XPOT_INC    GPIO_PIN_7

#define SCL_H()  (GPIOB->BSRR = GPIO_PIN_6)
#define SCL_L()  (GPIOB->BSRR = ((uint32_t)GPIO_PIN_6 << 16))
#define SDA_H()  (GPIOB->BSRR = GPIO_PIN_7)
#define SDA_L()  (GPIOB->BSRR = ((uint32_t)GPIO_PIN_7 << 16))

/* CubeMX'in urettigi dosyalar bunlari ariyor */
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim3;
DMA_HandleTypeDef hdma_adc1;

/* ---- Degiskenler ---- */
static int      xpot_pos    = 0;
static float    zero_tot_mv = ACS_ZERO_DEFAULT_MV;
#if USE_CHG_SENSOR
static float    zero_chg_mv = ACS_ZERO_DEFAULT_MV;
static float    i_chg_f_ma  = 0.0f;
#endif
static float    i_tot_f_ma  = 0.0f;
static int32_t  i_tot_ma    = 0;    /* 12 V toplam */
static int32_t  i_chg_ma    = 0;    /* pil tarafi sarj */
static int32_t  i_home_ma   = 0;    /* 12 V ev yuku */
static int32_t  vbat_mv     = 0;
static int      soc_pct     = 0;
static uint8_t  lcd_bl      = 0x08;

/* ---- Prototipler ---- */
void SystemClock_Config(void);
void Error_Handler(void);
static void GPIO_Init(void);
static void DWT_Init(void);
static void delay_us(uint32_t us);
static void ADC_Init_Raw(void);
static uint16_t adc_read(uint8_t ch);
static float adc_read_avg_mv(uint8_t ch, uint16_t n);
static void xpot_step(int steps, int up);
static void xpot_home(void);
static void xpot_set(int target);
static void lcd_init(void);
static void lcd_print(uint8_t row, const char *s);
static int  soc_from_mv(int32_t mv);

/* Akim yokken sensorun verdigi gerilimi olcer. Yukler kapali olmali. */
static float acs_zero(uint8_t ch)
{
    char b[24];
    float z = adc_read_avg_mv(ch, 512) * ACS_DIVIDER_RATIO;
    snprintf(b, sizeof(b), "Sifir%d: %dmV", (int)ch, (int)z);
    lcd_print(0, b);
    if (z < ACS_ZERO_DEFAULT_MV - ACS_ZERO_TOL_MV || z > ACS_ZERO_DEFAULT_MV + ACS_ZERO_TOL_MV) {
        lcd_print(1, "HATALI! Yuk acik");
        HAL_Delay(3000);
        return ACS_ZERO_DEFAULT_MV;
    }
    lcd_print(1, "Tamam");
    HAL_Delay(1000);
    return z;
}

static float acs_read_ma(uint8_t ch, float zero_mv)
{
    float ma = (adc_read_avg_mv(ch, 256) * ACS_DIVIDER_RATIO - zero_mv) * 1000.0f / ACS_SENS_MV_PER_A;
    return (ma < 0) ? -ma : ma;
}

#if RUN_MODE == 0 && !USE_XPOT
/* Ev yukunden artan akimi araca ayirir.
 * Bu bir hesap; dijital pot baglanana kadar gercek sarj akimini degistirmez. */
static int hedef_sarj(float ev_ma)
{
    int32_t s = SARJ_MAX_MA;
    if (vbat_mv < VBAT_MIN_MV || vbat_mv >= VBAT_FULL_MV) return 0;      /* pil yok ya da dolu */
    if (vbat_mv < VBAT_PRECHARGE_MV)
        s = SARJ_MAX_MA / 5;
    else if (vbat_mv > VBAT_TAPER_START_MV)
        s = (SARJ_MAX_MA * (VBAT_FULL_MV - vbat_mv)) / (VBAT_FULL_MV - VBAT_TAPER_START_MV);
    int32_t bos = I_TOTAL_LIMIT_MA - (int32_t)ev_ma;
    if (bos < 0) bos = 0;
    return (int)((bos < s) ? bos : s);
}

/* Sifir ayarini flash'ta saklar, reset atinca silinmez */
#define KAYIT_ADR    0x0801FC00U
#define KAYIT_IMZA   0x5A31U
static int acs_yon = 0;             /* akim yonu, 0: henuz belli degil */

static int kayit_oku(void)
{
    const volatile uint16_t *p = (const volatile uint16_t *)KAYIT_ADR;
    if (p[0] != KAYIT_IMZA || p[3] != (uint16_t)(p[0] ^ p[1] ^ p[2])) return 0;
    if (p[1] < 20000U || p[1] > 30000U || p[2] > 2U) return 0;
    zero_tot_mv = (float)p[1] / 10.0f;
    acs_yon = (p[2] == 1U) ? 1 : (p[2] == 2U) ? -1 : 0;
    return 1;
}

static void kayit_yaz(void)
{
    uint16_t d[4];
    FLASH_EraseInitTypeDef e = {0};
    uint32_t hata = 0;
    d[0] = KAYIT_IMZA;
    d[1] = (uint16_t)(zero_tot_mv * 10.0f);
    d[2] = (acs_yon > 0) ? 1U : (acs_yon < 0) ? 2U : 0U;
    d[3] = (uint16_t)(d[0] ^ d[1] ^ d[2]);
    e.TypeErase   = FLASH_TYPEERASE_PAGES;
    e.PageAddress = KAYIT_ADR;
    e.NbPages     = 1;
    HAL_FLASH_Unlock();
    if (HAL_FLASHEx_Erase(&e, &hata) == HAL_OK)
        for (uint32_t k = 0; k < 4; k++)
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, KAYIT_ADR + 2U * k, d[k]);
    HAL_FLASH_Lock();
}

static int buton_basili(void) { return HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != GPIO_PIN_SET; }

/* Yukler kapaliyken sifir ayari yapar, olursa 1 doner */
static int sifirla(void)
{
    char b[24];
    lcd_print(0, "SIFIRLANIYOR...");
    lcd_print(1, "Yukler KAPALI mi");
    HAL_Delay(1000);
    float z = adc_read_avg_mv(0, 16384) * ACS_DIVIDER_RATIO;
    if (z < 2100.0f || z > 2900.0f) {
        lcd_print(0, "SENSOR HATASI");
        snprintf(b, sizeof(b), "Sensor: %dmV", (int)z);
        lcd_print(1, b);
        HAL_Delay(3000);
        return 0;
    }
    zero_tot_mv = z;
    kayit_yaz();
    lcd_print(0, "SIFIR KAYDEDILDI");
    snprintf(b, sizeof(b), "Sifir: %dmV", (int)z);
    lcd_print(1, b);
    HAL_Delay(1500);
    return 1;
}

/* Dijital pot yokken calisan ana dongu.
 * Mavi buton: sifir ayari (yukler kapali olmali)
 * Mavi buton + reset: eski ayari siler, bastan sorar */
static void izleme_dongusu(void)
{
    char l0[40], l1[40];
    float ref = 0.0f, last = 0.0f;
    int ev = 0;
    uint32_t ev_t = 0;

    if (!kayit_oku() || buton_basili()) {
        acs_yon = 0;
        lcd_print(0, "YUKLERI KAPAT");
        lcd_print(1, "MAVI BUTONA BAS");
        while (buton_basili()) HAL_Delay(20);       /* buton birakilsin */
        do {
            while (!buton_basili()) HAL_Delay(20);
        } while (!sifirla());
    }

    while (1)
    {
        if (buton_basili() && sifirla()) { ref = 0.0f; ev = 0; }

        float s = adc_read_avg_mv(0, 8192) * ACS_DIVIDER_RATIO;     /* yaklasik 0.26 s ortalama */
        float i = (s - zero_tot_mv) * 1000.0f / ACS_SENS_MV_PER_A;

        /* Kablo ters bagli olabilir, yonu ilk yukten anla */
        if (acs_yon == 0 && (i >= 100.0f || i <= -100.0f)) {
            acs_yon = (i > 0) ? 1 : -1;
            kayit_yaz();
        }
        if (acs_yon < 0) i = -i;
        int sifir_kaydi = (i < -80.0f);             /* akim eksi cikiyorsa sifir ayari yanlis */
        if (i < ACS_DEADBAND_MA) i = 0;
        i_tot_ma = (int32_t)i;

        vbat_mv = (int32_t)(adc_read_avg_mv(1, 256) * VBAT_DIVIDER_RATIO);
        soc_pct = soc_from_mv(vbat_mv);

        /* Yuk 80 mA'den fazla degisti mi? */
        uint32_t now = HAL_GetTick();
        float d = i - (ev ? last : ref);
        if (d >= 80.0f || d <= -80.0f) {
            if (ev && now - ev_t > 1200U) ref = last;   /* mesaj bitmeden yeni yuk geldi */
            ev = 1; last = i; ev_t = now;
        } else if (ev && now - ev_t <= 1200U) {
            last = i;                                   /* akim oturana kadar takip et */
        }
        if (ev && now - ev_t > EVENT_SHOW_MS) { ev = 0; ref = i; }
        if (!ev) ref += 0.1f * (i - ref);

        int diff  = (int)(i - ref);
        int eski  = hedef_sarj(ref);
        int hedef = hedef_sarj(i);
        int hfark = hedef - eski;
        int toplam = (int)i_tot_ma + hedef;             /* ev + sarj */
        int guc_dw = (int)((float)toplam * VIN_MV / 100000.0f);   /* 0.1 W */
        int sayi  = ev && (now - ev_t > EVENT_YAZI_MS);

        if (s < 500.0f || s > 4700.0f)         snprintf(l0, sizeof(l0), "SENSOR HATASI");
        else if (sifir_kaydi)                  snprintf(l0, sizeof(l0), "SIFIR KAYDI!");
        else                                   snprintf(l0, sizeof(l0), "EV:%d SRJ:%d", (int)i_tot_ma, hedef);

        int v1 = (int)(vbat_mv / 1000), v2 = (int)((vbat_mv % 1000) / 10);

        if (i_tot_ma > I_TOTAL_LIMIT_MA) snprintf(l1, sizeof(l1), "SINIR ASILDI!");
        else if (vbat_mv < VBAT_MIN_MV) {
            if (ev && diff >= 80)        snprintf(l1, sizeof(l1), "PIL YOK YUK +");
            else if (ev && diff <= -80)  snprintf(l1, sizeof(l1), "PIL YOK YUK -");
            else                         snprintf(l1, sizeof(l1), "PIL YOK");
        }
        else if (sayi && (hfark <= -20 || hfark >= 20))
                                         snprintf(l1, sizeof(l1), "SARJ %d>%dmA", eski, hedef);
        else if (ev && hfark <= -20)     snprintf(l1, sizeof(l1), "%d.%02dV SARJ AZALT", v1, v2);
        else if (ev && hfark >= 20)      snprintf(l1, sizeof(l1), "%d.%02dV SARJ ARTIR", v1, v2);
        else if (ev && diff >= 80)       snprintf(l1, sizeof(l1), "%d.%02dV YUK ARTTI", v1, v2);
        else if (ev && diff <= -80)      snprintf(l1, sizeof(l1), "%d.%02dV YUK AZALDI", v1, v2);
        else if ((now / 3000U) % 2U)     snprintf(l1, sizeof(l1), "%d.%dW PIL:%%%d", guc_dw / 10, guc_dw % 10, soc_pct);
        else                             snprintf(l1, sizeof(l1), "TOPLAM%d %d.%02dV", toplam, v1, v2);

        if (sifir_kaydi)
            snprintf(l1, sizeof(l1), "Yuk kapat+MAVI");

        lcd_print(0, l0);
        lcd_print(1, l1);
        HAL_Delay(200);
    }
}
#endif

/* ---- Ana program ---- */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_Init();
    DWT_Init();
    ADC_Init_Raw();
    xpot_home();                    /* sarji en dusukten baslat */
    lcd_init();
    (void)xpot_set;

#if RUN_MODE == 0 && !USE_XPOT
    izleme_dongusu();
#endif

    lcd_print(0, "Tum yukleri");
    lcd_print(1, "KAPAT (4 sn)");
    HAL_Delay(4000);
    zero_tot_mv = acs_zero(0);
#if USE_CHG_SENSOR
    zero_chg_mv = acs_zero(4);
#endif

    uint32_t t_ctrl = HAL_GetTick();
    uint32_t t_lcd  = t_ctrl;

#if RUN_MODE == 2
    int btn_old = 1;
#endif
#if RUN_MODE == 0
    const char *alarm   = "";
    int      ovp        = 0;
    int      ev_dir     = 0;        /* -1: sarj azaliyor, +1: artiyor */
    int32_t  ev_from    = 0;
    uint32_t ev_t       = 0;
#endif

    while (1)
    {
        uint32_t now = HAL_GetTick();

        if (now - t_ctrl >= CONTROL_PERIOD_MS)
        {
            t_ctrl = now;

            /* Olcumler */
            i_tot_f_ma += I_FILTER_ALPHA * (acs_read_ma(0, zero_tot_mv) - i_tot_f_ma);
            i_tot_ma = (int32_t)i_tot_f_ma;
            if (i_tot_ma < ACS_DEADBAND_MA) i_tot_ma = 0;

            vbat_mv = (int32_t)(adc_read_avg_mv(1, 64) * VBAT_DIVIDER_RATIO);
            soc_pct = soc_from_mv(vbat_mv);

#if USE_CHG_SENSOR
            i_chg_f_ma += I_FILTER_ALPHA * (acs_read_ma(4, zero_chg_mv) - i_chg_f_ma);
            i_chg_ma = (int32_t)i_chg_f_ma;
            if (i_chg_ma < ACS_DEADBAND_MA) i_chg_ma = 0;
#else
            i_chg_ma = xpot_pos * CHG_MA_PER_STEP;      /* sensor yok, tahmini deger */
#endif
            /* Ev yuku = toplam - sarjin 12 V'tan cektigi */
            i_home_ma = i_tot_ma - (int32_t)((float)i_chg_ma * (float)vbat_mv / (VIN_MV * XL_EFF));
            if (i_home_ma < 0) i_home_ma = 0;

#if RUN_MODE == 2
            int btn = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET);
            if (btn_old && !btn) {
                int next = xpot_pos + 5;
                xpot_set(next > XPOT_MAX_STEP ? 0 : next);
            }
            btn_old = btn;
#endif

#if RUN_MODE == 0
            /* Pil en fazla ne kadar akim alabilir? */
            int32_t i_max = I_CHG_MAX_MA;
            alarm = "";
            if (vbat_mv < VBAT_PRECHARGE_MV) i_max = I_CHG_PRECHARGE_MA;
            if (vbat_mv > VBAT_TAPER_START_MV) {
                int32_t rem = VBAT_FULL_MV - vbat_mv;
                if (rem < 0) rem = 0;
                i_max = (I_CHG_MAX_MA * rem) / (VBAT_FULL_MV - VBAT_TAPER_START_MV);
            }
            if (vbat_mv >= VBAT_OVP_MV)              ovp = 1;
            else if (vbat_mv < VBAT_TAPER_START_MV)  ovp = 0;
            if (ovp)                    { i_max = 0; alarm = "ASIRI GERILIM"; }
            if (vbat_mv < VBAT_MIN_MV)  { i_max = 0; alarm = "PIL YOK/BOZUK"; }

            /* Toplam akim sinirin neresinde? */
            int32_t err = I_TOTAL_LIMIT_MA - i_tot_ma;
            int cmd = 0, budget_cut = 0;
            if (err < 0) {
                cmd = (int)(err / 8) - 1;               /* cok astiysa hizli kis */
                if (cmd < -10) cmd = -10;
                budget_cut = 1;
            } else if (err > LIMIT_HYST_MA) {
                cmd = 1;
            }

            /* Pil siniri her zaman once gelir */
            int target = xpot_pos + cmd;
#if USE_CHG_SENSOR
            if (i_chg_ma > i_max) {
                int down = 1 + (int)((i_chg_ma - i_max) / 50);
                if (target > xpot_pos - down) { target = xpot_pos - down; budget_cut = 0; }
            } else if (cmd > 0 && (i_chg_ma > i_max - 20 || i_chg_ma == 0)) {
                /* sinira yaklasti ya da anahtar acik, bekle */
                if (i_chg_ma != 0 || xpot_pos >= 10) target = xpot_pos;
            }
            if (i_chg_ma == 0 && target > 10) target = 10;
            if (i_max == 0) target = 0;
#else
            int pos_max = (int)(i_max / CHG_MA_PER_STEP);
            if (target > pos_max) { if (pos_max < xpot_pos + cmd && cmd <= 0) budget_cut = 0; target = pos_max; }
#endif
            if (target < 0) target = 0;
            if (target > XPOT_MAX_STEP) target = XPOT_MAX_STEP;

            /* Potu ayarla, degisimi LCD icin not al */
            int moved = target - xpot_pos;
            if (moved != 0) {
                int dir = (moved > 0) ? 1 : (budget_cut ? -1 : 0);
                if (dir != 0) {
                    if (dir != ev_dir) ev_from = i_chg_ma;
                    ev_dir = dir;
                    ev_t   = now;
                }
                xpot_set(target);
            }
            if (now - ev_t > EVENT_SHOW_MS) ev_dir = 0;
            if (alarm[0] == '\0' && xpot_pos == 0 && err < 0) alarm = "EV YUKU FAZLA";
#endif
        }

        if (now - t_lcd >= LCD_PERIOD_MS)
        {
            t_lcd = now;
            char l0[40], l1[40];

#if RUN_MODE == 1
            snprintf(l0, sizeof(l0), "Toplam: %dmA", (int)i_tot_ma);
            snprintf(l1, sizeof(l1), "PIL %d.%02dV %%%d",
                     (int)(vbat_mv / 1000), (int)((vbat_mv % 1000) / 10), soc_pct);
#elif RUN_MODE == 2
            snprintf(l0, sizeof(l0), "POT TEST: %d", xpot_pos);
            snprintf(l1, sizeof(l1), "Toplam: %dmA", (int)i_tot_ma);
#else
            int32_t diff = i_chg_ma - ev_from;
            if (alarm[0] != '\0') {
                snprintf(l0, sizeof(l0), "%s", alarm);
            } else if (ev_dir < 0 && diff <= -20) {
                snprintf(l0, sizeof(l0), "EV YUKU ARTTI");
            } else if (ev_dir > 0 && diff >= 20) {
                snprintf(l0, sizeof(l0), "ARAC SARJI ARTTI");
            } else {
                snprintf(l0, sizeof(l0), "EV%4d SRJ%c%3dmA", (int)i_home_ma,
                         USE_CHG_SENSOR ? ' ' : '~', (int)i_chg_ma);
            }
            if (alarm[0] == '\0' && ((ev_dir < 0 && diff <= -20) || (ev_dir > 0 && diff >= 20)))
                snprintf(l1, sizeof(l1), "SARJ %d>%dmA", (int)ev_from, (int)i_chg_ma);
            else
                snprintf(l1, sizeof(l1), "PIL %d.%02dV %%%d",
                         (int)(vbat_mv / 1000), (int)((vbat_mv % 1000) / 10), soc_pct);
#endif
            lcd_print(0, l0);
            lcd_print(1, l1);
        }
    }
}

/* ---- Yardimci fonksiyonlar ---- */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    while ((DWT->CYCCNT - start) < ticks) { }
}

/* ADC okuma */
static void ADC_Init_Raw(void)
{
    __HAL_RCC_ADC1_CLK_ENABLE();
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_ADCPRE) | RCC_CFGR_ADCPRE_DIV8;   /* 8 MHz */

    ADC1->SMPR2 = (7U << 0) | (7U << 3) | (7U << 12);   /* kanal 0, 1 ve 4 */
    ADC1->SQR1  = 0;
    ADC1->CR2   = ADC_CR2_ADON;
    delay_us(10);
    ADC1->CR2  |= ADC_CR2_RSTCAL;
    while (ADC1->CR2 & ADC_CR2_RSTCAL) { }
    ADC1->CR2  |= ADC_CR2_CAL;
    while (ADC1->CR2 & ADC_CR2_CAL) { }
    ADC1->CR2   = ADC_CR2_ADON | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
}

static uint16_t adc_read(uint8_t ch)
{
    ADC1->SQR3 = ch;
    ADC1->CR2 |= ADC_CR2_SWSTART;
    uint32_t guard = 100000;
    while (!(ADC1->SR & ADC_SR_EOC) && --guard) { }
    return (uint16_t)ADC1->DR;
}

static float adc_read_avg_mv(uint8_t ch, uint16_t n)
{
    uint32_t sum = 0;
    adc_read(ch);
    for (uint16_t i = 0; i < n; i++) sum += adc_read(ch);
    return ((float)sum / (float)n) * VREF_MV / 4095.0f;
}

/* X9C103S: INC her dustugunde pot 1 adim kayar.
 * CS, INC dusukken birakilir ki konum EEPROM'a yazilmasin. */
static void xpot_step(int steps, int up)
{
    if (steps <= 0) return;
    HAL_GPIO_WritePin(XPOT_PORT, XPOT_UD, up ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XPOT_PORT, XPOT_INC, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(XPOT_PORT, XPOT_CS, GPIO_PIN_RESET);
    delay_us(5);
    for (int i = 0; i < steps; i++) {
        HAL_GPIO_WritePin(XPOT_PORT, XPOT_INC, GPIO_PIN_SET);
        delay_us(3);
        HAL_GPIO_WritePin(XPOT_PORT, XPOT_INC, GPIO_PIN_RESET);
        delay_us(3);
    }
    delay_us(5);
    HAL_GPIO_WritePin(XPOT_PORT, XPOT_CS, GPIO_PIN_SET);
}

static void xpot_home(void)
{
    xpot_step(XPOT_MAX_STEP + 5, XPOT_UP_INCREASES_CURRENT ? 0 : 1);
    xpot_pos = 0;
}

static void xpot_set(int target)
{
    if (target < 0) target = 0;
    if (target > XPOT_MAX_STEP) target = XPOT_MAX_STEP;
    int diff = target - xpot_pos;
    if (diff > 0)      xpot_step(diff,  XPOT_UP_INCREASES_CURRENT ? 1 : 0);
    else if (diff < 0) xpot_step(-diff, XPOT_UP_INCREASES_CURRENT ? 0 : 1);
    xpot_pos = target;
}

/* Gerilimden yaklasik pil yuzdesi */
static int soc_from_mv(int32_t mv)
{
    static const int16_t v[] = {3000, 3300, 3600, 3700, 3800, 3900, 4000, 4100, 4200};
    static const int8_t  p[] = {   0,    5,   20,   40,   60,   75,   85,   93,  100};
    if (mv <= v[0]) return 0;
    if (mv >= v[8]) return 100;
    for (int i = 0; i < 8; i++) {
        if (mv < v[i + 1])
            return p[i] + (int)((int32_t)(p[i + 1] - p[i]) * (mv - v[i]) / (v[i + 1] - v[i]));
    }
    return 100;
}

/* LCD (yazilimla I2C, PCF8574) */
static void i2c_start(void) { SDA_H(); SCL_H(); delay_us(5); SDA_L(); delay_us(5); SCL_L(); delay_us(5); }
static void i2c_stop(void)  { SDA_L(); SCL_H(); delay_us(5); SDA_H(); delay_us(5); }
static void i2c_write(uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        if (b & (1U << i)) SDA_H(); else SDA_L();
        delay_us(3); SCL_H(); delay_us(5); SCL_L(); delay_us(3);
    }
    SDA_H(); delay_us(3); SCL_H(); delay_us(5); SCL_L(); delay_us(3);
}
static void pcf_write(const uint8_t *buf, uint8_t len)
{
    i2c_start();
    i2c_write((uint8_t)(LCD_ADDR << 1));
    for (uint8_t i = 0; i < len; i++) i2c_write(buf[i]);
    i2c_stop();
}

#define LCD_RS 0x01
#define LCD_E  0x04

static void lcd_byte(uint8_t val, uint8_t rs)
{
    uint8_t hi = (val & 0xF0) | lcd_bl | (rs ? LCD_RS : 0);
    uint8_t lo = ((val << 4) & 0xF0) | lcd_bl | (rs ? LCD_RS : 0);
    uint8_t f[4] = { (uint8_t)(hi | LCD_E), hi, (uint8_t)(lo | LCD_E), lo };
    pcf_write(f, 4);
}
static void lcd_cmd(uint8_t c)  { lcd_byte(c, 0); if (c <= 0x03) HAL_Delay(2); }
static void lcd_data(uint8_t d) { lcd_byte(d, 1); }

static void lcd_nibble_init(uint8_t n)
{
    uint8_t hi = (uint8_t)((n << 4) | lcd_bl);
    uint8_t f[2] = { (uint8_t)(hi | LCD_E), hi };
    pcf_write(f, 2);
}

static void lcd_init(void)
{
    SDA_H(); SCL_H();
    HAL_Delay(50);
    lcd_nibble_init(0x3); HAL_Delay(5);
    lcd_nibble_init(0x3); HAL_Delay(1);
    lcd_nibble_init(0x3); HAL_Delay(1);
    lcd_nibble_init(0x2); HAL_Delay(1);
    lcd_cmd(0x28);
    lcd_cmd(0x0C);
    lcd_cmd(0x06);
    lcd_cmd(0x01);
}

static void lcd_print(uint8_t row, const char *s)
{
    lcd_cmd((uint8_t)(0x80 | (row ? 0x40 : 0x00)));
    for (int i = 0; i < 16; i++)
        lcd_data((*s) ? (uint8_t)*s++ : ' ');
}

/* Pin ayarlari */
static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Pin  = GPIO_PIN_0 | GPIO_PIN_1;
#if USE_CHG_SENSOR
    g.Pin |= GPIO_PIN_4;
#endif
    g.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &g);

    HAL_GPIO_WritePin(XPOT_PORT, XPOT_CS, GPIO_PIN_SET);
    HAL_GPIO_WritePin(XPOT_PORT, XPOT_UD | XPOT_INC, GPIO_PIN_RESET);
    g.Pin   = XPOT_CS | XPOT_UD | XPOT_INC;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(XPOT_PORT, &g);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    g.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &g);

    /* Mavi buton */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin   = GPIO_PIN_13;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);
}

/* Islemci saati: 64 MHz */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
    osc.PLL.PLLMUL          = RCC_PLL_MUL16;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line) { (void)file; (void)line; }
#endif
