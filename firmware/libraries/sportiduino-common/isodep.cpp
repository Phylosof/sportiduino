#include <Arduino.h>
#include "debug.h"
#include "isodep.h"

#define PCB_I_BLOCK     0x02
#define PCB_R_ACK       0xA2
#define PCB_R_NAK       0xB2
#define PCB_S_WTX       0xF2
#define PCB_S_DESELECT  0xC2
#define PCB_CHAINING    0x10
#define PCB_CID         0x08

static const uint8_t MAX_ERRORS = 5;
static const uint16_t EXCHANGE_TIMEOUT = 3000;  // ms, it should be less than the watchdog period

// Waiting time is 256*16/13.56MHz * 2^n = 0.302 ms * 2^n
static uint16_t waitingTimeMs(uint8_t n) {
    return ((302UL << n) + 999)/1000;
}

static uint16_t crcA(const uint8_t *data, uint8_t size) {
    uint16_t crc = 0x6363;
    while(size--) {
        uint8_t b = *data++ ^ (uint8_t)crc;
        b ^= b << 4;
        crc = (crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ (b >> 4);
    }
    return crc;
}

IsoDep::Result IsoDep::activate() {
    blockNumber = 0;
    fwi = 4;
    maxCardFrame = 32;

    frame[0] = 0xE0;  // RATS
    frame[1] = 0x50;  // we accept 64 bytes frames, CID = 0
    uint8_t size = 0;
    Result result = transceive(2, &size, 100);
    if(result != OK) {
        return result;
    }
    if(size == 0 || frame[0] != size) {
        return PROTOCOL;
    }

    uint8_t sfgi = 0;
    if(size > 1) {
        static const uint8_t frameSizes[] = {16, 24, 32, 40, 48};
        const uint8_t format = frame[1];
        const uint8_t fsci = format & 0x0F;
        maxCardFrame = fsci < sizeof(frameSizes) ? frameSizes[fsci] : FRAME_SIZE;
        uint8_t pos = 2;
        if(format & 0x10) {
            ++pos;  // skip TA, we always use 106 kbit/s
        }
        if((format & 0x20) && pos < size) {
            fwi = frame[pos] >> 4;
            sfgi = frame[pos] & 0x0F;
            if(fwi == 15) {
                fwi = 4;
            }
            if(sfgi > 11) {  // more than 0.6 s
                sfgi = 0;
            }
        }
    }
    // The card may need a pause before the first command
    delay(waitingTimeMs(sfgi));
    return OK;
}

IsoDep::Result IsoDep::exchange(const uint8_t *apdu, uint8_t apduSize, uint8_t *response, uint8_t *responseSize) {
    const uint8_t maxResponseSize = *responseSize;
    *responseSize = 0;
    if(apduSize > MAX_APDU_SIZE || apduSize + 3 > maxCardFrame) {
        return TOO_LONG;
    }

    const uint32_t startTime = millis();
    const uint16_t defaultTimeout = min(waitingTimeMs(fwi), EXCHANGE_TIMEOUT) + 10;
    uint16_t timeout = defaultTimeout;
    uint8_t errors = 0;
    bool chaining = false;
    uint8_t txSize = putIBlock(apdu, apduSize);

    while(millis() - startTime < EXCHANGE_TIMEOUT) {
        uint8_t size = 0;
        Result result = transceive(txSize, &size, timeout);
        timeout = defaultTimeout;

        if(result == OK) {
            const uint8_t pcb = frame[0];

            if((pcb & ~PCB_CID) == PCB_S_WTX && size >= 2) {
                // The card asks for more time
                const uint8_t multiplier = frame[1] & 0x3F;
                frame[0] = PCB_S_WTX;
                frame[1] = multiplier;
                txSize = 2;
                timeout = min((uint32_t)defaultTimeout*multiplier, (uint32_t)EXCHANGE_TIMEOUT);
                continue;
            }

            if((pcb & 0xE6) == PCB_I_BLOCK && (pcb & 1) == blockNumber) {
                const uint8_t headerSize = (pcb & PCB_CID) ? 2 : 1;
                if(size < headerSize || *responseSize + size - headerSize > maxResponseSize) {
                    return TOO_LONG;
                }
                memcpy(response + *responseSize, frame + headerSize, size - headerSize);
                *responseSize += size - headerSize;
                blockNumber ^= 1;
                errors = 0;
                if(!(pcb & PCB_CHAINING)) {
                    return OK;
                }
                // Ask for the next part of the response
                chaining = true;
                frame[0] = PCB_R_ACK | blockNumber;
                txSize = 1;
                continue;
            }

            if((pcb & 0xF6) == PCB_R_ACK && (pcb & 1) != blockNumber && !chaining) {
                // The card has not received our command
                if(++errors > MAX_ERRORS) {
                    return PROTOCOL;
                }
                txSize = putIBlock(apdu, apduSize);
                continue;
            }

            result = PROTOCOL;
        }

        if(++errors > MAX_ERRORS) {
            return result;
        }
        // Ask to repeat the last frame
        frame[0] = (chaining ? PCB_R_ACK : PCB_R_NAK) | blockNumber;
        txSize = 1;
    }
    return TIMEOUT;
}

void IsoDep::deselect() {
    uint8_t size = 0;
    frame[0] = PCB_S_DESELECT;
    transceive(1, &size, 20);
}

uint8_t IsoDep::putIBlock(const uint8_t *apdu, uint8_t size) {
    frame[0] = PCB_I_BLOCK | blockNumber;
    memcpy(frame + 1, apdu, size);
    return size + 1;
}

// MFRC522::PCD_TransceiveData() can't be used here because it doesn't wait a response long enough
IsoDep::Result IsoDep::transceive(uint8_t txSize, uint8_t *rxSize, uint16_t timeoutMs) {
    uint16_t crc = crcA(frame, txSize);
    frame[txSize] = crc & 0xFF;
    frame[txSize + 1] = crc >> 8;

    mfrc522.PCD_WriteRegister(MFRC522::CommandReg, MFRC522::PCD_Idle);
    mfrc522.PCD_WriteRegister(MFRC522::ComIrqReg, 0x7F);        // clear interrupt flags
    mfrc522.PCD_WriteRegister(MFRC522::FIFOLevelReg, 0x80);     // flush FIFO
    mfrc522.PCD_WriteRegister(MFRC522::RxModeReg, 0x08);        // ignore noise shorter than 4 bits
    mfrc522.PCD_WriteRegister(MFRC522::FIFODataReg, txSize + 2, frame);
    mfrc522.PCD_WriteRegister(MFRC522::BitFramingReg, 0x00);
    mfrc522.PCD_WriteRegister(MFRC522::CommandReg, MFRC522::PCD_Transceive);
    mfrc522.PCD_WriteRegister(MFRC522::BitFramingReg, 0x80);    // start sending

    const uint32_t startTime = millis();
    while(!(mfrc522.PCD_ReadRegister(MFRC522::ComIrqReg) & 0x30)) {  // RxIRq or IdleIRq
        if(millis() - startTime > timeoutMs) {
            mfrc522.PCD_WriteRegister(MFRC522::CommandReg, MFRC522::PCD_Idle);
            return TIMEOUT;
        }
    }

    const uint8_t error = mfrc522.PCD_ReadRegister(MFRC522::ErrorReg);
    const uint8_t size = mfrc522.PCD_ReadRegister(MFRC522::FIFOLevelReg) & 0x7F;
    const uint8_t lastBits = mfrc522.PCD_ReadRegister(MFRC522::ControlReg) & 0x07;
    if((error & 0x1B) || lastBits != 0 || size < 3 || size > FRAME_SIZE) {
        return BAD_FRAME;
    }
    mfrc522.PCD_ReadRegister(MFRC522::FIFODataReg, size, frame);
    crc = crcA(frame, size - 2);
    if(frame[size - 2] != (crc & 0xFF) || frame[size - 1] != (crc >> 8)) {
        return BAD_FRAME;
    }
    *rxSize = size - 2;
    return OK;
}
