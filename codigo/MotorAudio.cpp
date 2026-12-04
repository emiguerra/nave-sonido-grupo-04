#include "MotorAudio.h"
#include <cstdio>

// ================= SALIDA DE HARDWARE =================
#if AUDIO_MODO == AUDIO_MODO_PWM
// ---- Wokwi: un canal PWM por pin (GP14 izquierdo, GP16 derecho) ----
#include "pico/stdlib.h"
#include "hardware/pwm.h"

static unsigned pin_de(Canal c) { return c == CANAL_IZQUIERDO ? PIN_AUDIO_IZQ : PIN_AUDIO_DER; }

void MotorAudio::salida_iniciar() {
  for (unsigned pin : {PIN_AUDIO_IZQ, PIN_AUDIO_DER}) {
    gpio_set_function(pin, GPIO_FUNC_PWM);
    unsigned slice = pwm_gpio_to_slice_num(pin);
    pwm_set_clkdiv(slice, 125.0f);        // 125 MHz / 125 = 1 MHz
    pwm_set_wrap(slice, 999);
    pwm_set_gpio_level(pin, 0);
    pwm_set_enabled(slice, true);
  }
}

void MotorAudio::salida_tono(Canal canal, uint16_t hz, uint8_t volumen_pct) {
  unsigned pin = pin_de(canal);
  if (hz == 0 || volumen_pct == 0) {
    pwm_set_gpio_level(pin, 0);
    return;
  }
  unsigned slice = pwm_gpio_to_slice_num(pin);
  uint32_t wrap = 1000000u / hz;          // ticks por periodo
  if (wrap < 2) wrap = 2;
  if (wrap > 65535) wrap = 65535;
  uint32_t duty_pct = (uint32_t)PWM_DUTY_MAX_PCT * volumen_pct / 100;
  pwm_set_wrap(slice, wrap - 1);
  pwm_set_gpio_level(pin, wrap * duty_pct / 100);
}

void MotorAudio::salida_actualizar() {}

#else
// ---- Fisico: I2S hacia el Pico Audio Pack (PCM5100A) usando PIO + DMA ----
// El DMA alterna dos buffers; al terminar cada uno, una interrupcion lo vuelve a
// llenar. Asi el audio no se corta mientras el bucle principal escribe en la LCD.
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"

static_assert(PIN_I2S_LRCK == PIN_I2S_BCK + 1, "LRCK debe ser el pin siguiente a BCK");

static volatile uint16_t i2s_hz[2] = {0, 0};
static volatile uint8_t i2s_vol[2] = {0, 0};
static uint32_t i2s_fase[2] = {0, 0};
static uint32_t i2s_buffer[2][I2S_MUESTRAS_POR_BUFFER];  // 1 palabra = der (16 altos) + izq (16 bajos)
static int i2s_dma[2];

// Siguiente muestra de la onda cuadrada de un canal
static int16_t i2s_muestra(int canal) {
  uint32_t hz = i2s_hz[canal];
  if (hz == 0) { i2s_fase[canal] = 0; return 0; }
  i2s_fase[canal] += (uint32_t)(((uint64_t)hz << 32) / I2S_FRECUENCIA_MUESTREO);
  int amplitud = I2S_AMPLITUD_MAX * i2s_vol[canal] / 100;
  return (int16_t)((i2s_fase[canal] & 0x80000000u) ? -amplitud : amplitud);
}

static void i2s_llenar(uint32_t* destino) {
  for (int i = 0; i < I2S_MUESTRAS_POR_BUFFER; i++) {
    uint16_t izq = (uint16_t)i2s_muestra(CANAL_IZQUIERDO);
    uint16_t der = (uint16_t)i2s_muestra(CANAL_DERECHO);
    destino[i] = ((uint32_t)der << 16) | izq;
  }
}

static void i2s_irq() {
  for (int i = 0; i < 2; i++) {
    if (!dma_channel_get_irq1_status(i2s_dma[i])) continue;
    dma_channel_acknowledge_irq1(i2s_dma[i]);
    i2s_llenar(i2s_buffer[i]);
    dma_channel_set_read_addr(i2s_dma[i], i2s_buffer[i], false);  // lo dispara el otro canal
  }
}

void MotorAudio::salida_iniciar() {
  gpio_init(PIN_I2S_MUTE);
  gpio_set_dir(PIN_I2S_MUTE, GPIO_OUT);
  gpio_put(PIN_I2S_MUTE, 0);   // silenciado mientras arrancan los relojes

  // Programa PIO de I2S (el mismo de pico-extras). Side-set: bit0 = BCK, bit1 = LRCK
  static uint16_t instrucciones[8];
  const uint16_t codigo[8] = {
    (uint16_t)(pio_encode_out(pio_pins, 1) | pio_encode_sideset(2, 2)),
    (uint16_t)(pio_encode_jmp_x_dec(0)     | pio_encode_sideset(2, 3)),
    (uint16_t)(pio_encode_out(pio_pins, 1) | pio_encode_sideset(2, 0)),
    (uint16_t)(pio_encode_set(pio_x, 14)   | pio_encode_sideset(2, 1)),
    (uint16_t)(pio_encode_out(pio_pins, 1) | pio_encode_sideset(2, 0)),
    (uint16_t)(pio_encode_jmp_x_dec(4)     | pio_encode_sideset(2, 1)),
    (uint16_t)(pio_encode_out(pio_pins, 1) | pio_encode_sideset(2, 2)),
    (uint16_t)(pio_encode_set(pio_x, 14)   | pio_encode_sideset(2, 3)),  // entrada
  };
  for (int i = 0; i < 8; i++) instrucciones[i] = codigo[i];
  static pio_program_t programa = {};
  programa.instructions = instrucciones;
  programa.length = 8;
  programa.origin = -1;

  PIO pio;
  uint sm, offset;
  // Busca un bloque PIO libre (el chip WiFi de la Pico 2 W tambien puede usar uno)
  if (!pio_claim_free_sm_and_add_program_for_gpio_range(&programa, &pio, &sm, &offset,
                                                        PIN_I2S_DATA, 3, true)) {
    printf("[AUDIO] no hay PIO libre\n");
    return;
  }

  for (unsigned pin : {PIN_I2S_DATA, PIN_I2S_BCK, PIN_I2S_LRCK}) pio_gpio_init(pio, pin);
  pio_sm_config c = pio_get_default_sm_config();
  sm_config_set_wrap(&c, offset, offset + 7);
  sm_config_set_sideset(&c, 2, false, false);
  sm_config_set_sideset_pins(&c, PIN_I2S_BCK);
  sm_config_set_out_pins(&c, PIN_I2S_DATA, 1);
  sm_config_set_out_shift(&c, false, true, 32);   // MSB primero, autopull de 32 bits
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);
  // 64 ciclos de PIO por muestra estereo (2 ciclos x 32 bits)
  sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / (I2S_FRECUENCIA_MUESTREO * 64.0f));
  pio_sm_init(pio, sm, offset + 7, &c);
  pio_sm_set_consecutive_pindirs(pio, sm, PIN_I2S_DATA, 3, true);

  i2s_dma[0] = dma_claim_unused_channel(true);
  i2s_dma[1] = dma_claim_unused_channel(true);
  for (int i = 0; i < 2; i++) {
    i2s_llenar(i2s_buffer[i]);
    dma_channel_config d = dma_channel_get_default_config(i2s_dma[i]);
    channel_config_set_transfer_data_size(&d, DMA_SIZE_32);
    channel_config_set_read_increment(&d, true);
    channel_config_set_write_increment(&d, false);
    channel_config_set_dreq(&d, pio_get_dreq(pio, sm, true));
    channel_config_set_chain_to(&d, i2s_dma[1 - i]);
    dma_channel_configure(i2s_dma[i], &d, &pio->txf[sm], i2s_buffer[i],
                          I2S_MUESTRAS_POR_BUFFER, false);
    dma_channel_set_irq1_enabled(i2s_dma[i], true);
  }
  irq_add_shared_handler(DMA_IRQ_1, i2s_irq, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
  irq_set_enabled(DMA_IRQ_1, true);

  dma_channel_start(i2s_dma[0]);
  pio_sm_set_enabled(pio, sm, true);
  sleep_ms(10);                // solo al arrancar
  gpio_put(PIN_I2S_MUTE, 1);   // quita el mute (XSMT en alto)
}

void MotorAudio::salida_tono(Canal canal, uint16_t hz, uint8_t volumen_pct) {
  i2s_vol[canal] = volumen_pct;
  i2s_hz[canal] = hz;
}

void MotorAudio::salida_actualizar() {}   // el DMA y su interrupcion hacen el trabajo
#endif

// ================= MOTOR =================
MotorAudio::MotorAudio() : volumen_(VOLUMEN_INICIAL_PCT) {}

void MotorAudio::iniciar() { salida_iniciar(); }

void MotorAudio::encolar(int v, const ListaNotas& notas, Modo modo) {
  Voz& voz = voces_[v];
  if (modo == Modo::REEMPLAZAR) {
    voz.cola.clear();
    voz.activa = false;
    voz.hz = 0;
    salida_tono((Canal)v, 0, volumen_);
  }
  for (const Nota& n : notas) {
    if ((int)voz.cola.size() >= MAX_NOTAS_EN_COLA) break;
    voz.cola.push_back(n);
  }
}

void MotorAudio::reproducir(Canal canal, const ListaNotas& notas, Modo modo) {
  if (canal == CANAL_AMBOS) {
    encolar(0, notas, modo);
    encolar(1, notas, modo);
  } else {
    encolar((int)canal, notas, modo);
  }
}

void MotorAudio::actualizar(uint32_t ahora_ms) {
  for (int i = 0; i < 2; i++) {
    Voz& v = voces_[i];
    if (v.activa && (int32_t)(ahora_ms - v.fin_ms) < 0) continue;  // sigue la nota actual
    if (v.cola.empty()) {
      if (v.activa) {
        v.activa = false;
        v.hz = 0;
        salida_tono((Canal)i, 0, volumen_);
      }
      continue;
    }
    Nota n = v.cola.front();
    v.cola.pop_front();
    uint32_t base = v.activa ? v.fin_ms : ahora_ms;  // evita acumular retraso
    v.activa = true;
    v.fin_ms = base + n.duracion_ms;
    v.hz = n.frecuencia_hz;
    salida_tono((Canal)i, v.hz, volumen_);
  }
  salida_actualizar();
}

void MotorAudio::silenciar() {
  for (int i = 0; i < 2; i++) {
    voces_[i].cola.clear();
    voces_[i].activa = false;
    voces_[i].hz = 0;
    salida_tono((Canal)i, 0, volumen_);
  }
}

void MotorAudio::establecer_volumen(uint8_t porcentaje) {
  if (porcentaje > 100) porcentaje = 100;
  if (porcentaje == volumen_) return;
  volumen_ = porcentaje;
  for (int i = 0; i < 2; i++)
    if (voces_[i].activa) salida_tono((Canal)i, voces_[i].hz, volumen_);
}

// ================= SONIDOS =================
static ListaNotas pitidos(uint16_t hz, int n, uint16_t on, uint16_t off) {
  ListaNotas l;
  for (int i = 0; i < n; i++) {
    l.push_back({hz, on});
    if (i < n - 1 && off > 0) l.push_back({0, off});
  }
  return l;
}

ListaNotas MotorAudio::sonido_inicio() { return {{440, 80}, {660, 80}, {880, 80}}; }
ListaNotas MotorAudio::sonido_enemigo_presente() { return {{880, 120}}; }
ListaNotas MotorAudio::sonido_enemigo_se_acerca() { return {{1200, 50}, {0, 50}, {1200, 50}}; }
ListaNotas MotorAudio::sonido_ataque() { return {{220, 400}}; }
ListaNotas MotorAudio::sonido_obstaculo() { return pitidos(300, 4, 60, 60); }
ListaNotas MotorAudio::sonido_disparo() { return {{1500, 30}}; }
ListaNotas MotorAudio::sonido_explosion() { return {{600, 40}, {500, 40}, {400, 40}, {300, 40}, {200, 40}}; }
ListaNotas MotorAudio::sonido_impacto() { return {{300, 30}, {200, 30}, {300, 30}, {200, 30}}; }
ListaNotas MotorAudio::sonido_ultima_vida() { return pitidos(700, 3, 100, 100); }
ListaNotas MotorAudio::sonido_recompensa() { return {{523, 90}, {659, 90}, {784, 90}, {1047, 90}}; }
ListaNotas MotorAudio::sonido_pausa() { return {{600, 100}, {400, 100}}; }
ListaNotas MotorAudio::sonido_level_up() {
  return {{523, 70}, {659, 70}, {784, 70}, {1047, 70}, {1319, 140}};
}

ListaNotas MotorAudio::sonido_derrota() {
  // "trombon triste": 3 notas descendentes y una final larga con vibrato
  ListaNotas l = {{392, 300}, {370, 300}, {349, 300}};
  for (int i = 0; i < 8; i++) {
    l.push_back({330, 60});
    l.push_back({310, 60});
  }
  return l;
}

ListaNotas MotorAudio::sonido_puntaje_final(int puntos) {
  int n = puntos / 10;
  if (n > PUNTAJE_PITIDOS_MAX) n = PUNTAJE_PITIDOS_MAX;
  return pitidos(1000, n, 80, 80);
}