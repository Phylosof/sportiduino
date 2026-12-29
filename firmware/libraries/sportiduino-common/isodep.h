#ifndef SPORTIDUINO_ISODEP_H
#define SPORTIDUINO_ISODEP_H

#include <MFRC522.h>

/**
 * Reader side of ISO/IEC 14443-4 (ISO-DEP, T=CL) for MFRC522.
 * Android phones in card emulation mode (HCE) speak this protocol only.
 */
class IsoDep {
public:
    enum Result : uint8_t {
        OK        = 0,
        TIMEOUT   = 1,
        BAD_FRAME = 2,
        PROTOCOL  = 3,
        TOO_LONG  = 4
    };

    // Frame is limited by FIFO of MFRC522: 1 byte of header, data, 2 bytes of CRC
    static const uint8_t FRAME_SIZE = 64;
    static const uint8_t MAX_APDU_SIZE = FRAME_SIZE - 3;

    explicit IsoDep(MFRC522 &mfrc522) : mfrc522(mfrc522) {}

    /**
     * Switches the selected card to ISO-DEP protocol (RATS command)
     */
    Result activate();

    /**
     * Sends APDU and receives a response
     * @param responseSize in: buffer size, out: response size
     */
    Result exchange(const uint8_t *apdu, uint8_t apduSize, uint8_t *response, uint8_t *responseSize);

    void deselect();

private:
    uint8_t putIBlock(const uint8_t *apdu, uint8_t size);
    // Sends the frame and puts a response into the same buffer
    Result transceive(uint8_t txSize, uint8_t *rxSize, uint16_t timeoutMs);

    MFRC522 &mfrc522;
    uint8_t frame[FRAME_SIZE];
    uint8_t blockNumber = 0;
    uint8_t fwi = 4;            // frame waiting time integer
    uint16_t maxCardFrame = 32;
};

#endif // SPORTIDUINO_ISODEP_H
