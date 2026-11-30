#ifndef Ibus_h
#define Ibus_h

#include <Arduino.h>
#include <Stream.h>

// FlySky iBUS receiver (e.g. FS-iA6B, FS-iA10B), 115200 baud, receive only.
// The receiver sends a 32-byte frame every 7 ms:
//   0x20 0x40 | 14 channels, uint16 little-endian, 1000..2000 [us] | checksum
// checksum = 0xFFFF - sum of the 30 bytes before it (little-endian).
//
// Signal loss: depending on the transmitter's failsafe setting, the receiver
// either stops sending (detected here by ok()) or sends the failsafe values.
#define IBUS_FRAME_LENGTH   32
#define IBUS_CHANNELS       14

class Ibus{
  public:
    Ibus(Stream &serial) : _serial(serial) {}
    void receive();                          // call often: reads the available bytes
    bool ok();                               // valid frame within IBUS_TIMEOUT
    uint16_t channel(uint8_t n);             // n = 1..14, [us] 1000..2000 (1500 before any frame)
    uint32_t getFrameCount(){ return _frameCount; }   // number of valid frames received

  private:
    void decodeFrame();
    Stream &_serial;
    uint8_t _frame[IBUS_FRAME_LENGTH];
    uint8_t _idx = 0;
    uint16_t _channels[IBUS_CHANNELS] = {1500, 1500, 1500, 1500, 1500, 1500, 1500,
                                         1500, 1500, 1500, 1500, 1500, 1500, 1500};
    uint32_t _frameCount = 0;
    uint32_t _lastFrameMs = 0;
};

#endif
