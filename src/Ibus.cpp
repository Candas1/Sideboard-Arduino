#include "config.h"

#ifdef IBUS

#include "Ibus.h"

#define IBUS_HEADER1  0x20    // frame length
#define IBUS_HEADER2  0x40    // command: channel values

void Ibus::receive(){
  while (_serial.available()){
    uint8_t b = _serial.read();
    // Resynchronise on the two header bytes
    if (_idx == 0 && b != IBUS_HEADER1) continue;
    if (_idx == 1 && b != IBUS_HEADER2) { _idx = 0; continue; }
    _frame[_idx++] = b;
    if (_idx == IBUS_FRAME_LENGTH){
      decodeFrame();
      _idx = 0;
    }
  }
}

void Ibus::decodeFrame(){
  uint16_t checksum = 0xFFFF;
  for (uint8_t i = 0; i < IBUS_FRAME_LENGTH - 2; i++) checksum -= _frame[i];
  uint16_t received = _frame[IBUS_FRAME_LENGTH - 2] | (_frame[IBUS_FRAME_LENGTH - 1] << 8);
  if (checksum != received) return;                       // corrupted frame: ignore it

  for (uint8_t n = 0; n < IBUS_CHANNELS; n++){
    _channels[n] = _frame[2 + 2 * n] | ((_frame[3 + 2 * n] & 0x0F) << 8);   // 12-bit value
  }
  _frameCount++;
  _lastFrameMs = millis();
}

bool Ibus::ok(){
  return _frameCount > 0 && (millis() - _lastFrameMs < IBUS_TIMEOUT);
}

uint16_t Ibus::channel(uint8_t n){
  if (n < 1 || n > IBUS_CHANNELS) return 1500;
  return _channels[n - 1];
}

#endif // IBUS
