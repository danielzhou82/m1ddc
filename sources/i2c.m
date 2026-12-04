@import Foundation;

#include "i2c.h"
#include "utils.h"

useconds_t ddcReadWait = DDC_READ_WAIT;

static int getBytesUsed(UInt8* data) {
    int bytes = 0;
    // Check up to DDC_BUFFER_SIZE bytes, not sizeof(data) which is just pointer size
    for (int i = 0; i < DDC_BUFFER_SIZE; ++i) {
        if (data[i] != 0) {
            bytes = i + 1;
        }
    }
    return bytes;
}

// Function to get ready for DDC operations for a specific display attribute
DDCPacket createDDCPacket(UInt8 attrCode) {
    DDCPacket packet = {};
    packet.data[2] = attrCode;
    packet.inputAddr = packet.data[2] == INPUT_ALT ? ALTERNATE_INPUT_ADDRESS : DEFAULT_INPUT_ADDRESS;
    return packet;
}

// Prepare DDC packet for read
void prepareDDCRead(DDCPacket *packet) {
    UInt8* data = packet->data;
    data[0] = 0x82;
    data[1] = 0x01;
    data[3] = 0x6E ^ packet->inputAddr ^ data[0] ^ data[1] ^ data[2];
}

// Prepare DDC packet for write
void prepareDDCWrite(DDCPacket *packet, UInt16 newValue) {
    UInt8* data = packet->data;
    data[0] = 0x84;
    data[1] = 0x03;
    data[3] = (newValue) >> 8;
    data[4] = newValue & 255;
    data[5] = 0x6E ^ packet->inputAddr ^ data[0] ^ data[1] ^ data[2] ^ data[3] ^ data[4];
}


IOReturn performDDCReadAtChipAddress(IOAVServiceRef avService, UInt32 chipAddress, DDCPacket *packet) {
    memset(packet->data, 0, sizeof(UInt8) * DDC_BUFFER_SIZE);
    usleep(ddcReadWait);
    return IOAVServiceReadI2C(avService, chipAddress, packet->inputAddr, packet->data, 12);
}

IOReturn performDDCWriteAtChipAddress(IOAVServiceRef avService, UInt32 chipAddress, DDCPacket *packet) {
    IOReturn ret;

    for (int i = 0; i < DDC_ITERATIONS; ++i) {
        usleep(DDC_WAIT);
        if ((ret = IOAVServiceWriteI2C(avService, chipAddress, packet->inputAddr, packet->data, getBytesUsed(packet->data)))) {
            return ret;
        }
    }
    return ret;
}

IOReturn performDDCRead(IOAVServiceRef avService, DDCPacket *packet) {
    return performDDCReadAtChipAddress(avService, DDC_CHIP_ADDRESS_DEFAULT, packet);
}

IOReturn performDDCWrite(IOAVServiceRef avService, DDCPacket *packet) {
    return performDDCWriteAtChipAddress(avService, DDC_CHIP_ADDRESS_DEFAULT, packet);
}


// Check that the bytes read are a "Get VCP Feature Reply" for the requested code: source 0x6E, length 0x88,
// opcode 0x02, result code, VCP code, type, max (2 bytes), current (2 bytes), then a checksum (0x50 XOR every
// byte before it). An empty buffer, an echo of the request or a shifted reply is invalid. In a reply that checks
// out, result 0x00 carries a value and 0x01 means the display doesn't support the code (as ddcutil reads it).
DDCReplyStatus checkDDCReply(UInt8 *data, UInt8 attrCode) {
    if (data[0] != 0x6E || data[1] != 0x88 || data[2] != 0x02 || data[4] != attrCode) {
        return DDC_REPLY_INVALID;
    }
    UInt8 checksum = 0x50;
    for (int i = 0; i < 10; ++i) {
        checksum ^= data[i];
    }
    if (checksum != data[10]) {
        return DDC_REPLY_INVALID;
    }
    if (data[3] == 0x00) {
        return DDC_REPLY_OK;
    }
    if (data[3] == 0x01) {
        return DDC_REPLY_UNSUPPORTED;
    }
    return DDC_REPLY_INVALID;
}

DDCValue convertI2CtoDDC(char *i2cBytes) {
    DDCValue displayAttr = {};
    NSData *i2cData = [NSData dataWithBytes:(const void *)i2cBytes length:(NSUInteger)11];
    // DDC/CI "Get VCP Feature Reply": maximum value is in bytes [6..7] and the
    // current value in bytes [8..9], both big-endian.
    NSRange maxValueRange = {6, 2};
    uint16_t maxValue = 0;
    [[i2cData subdataWithRange:maxValueRange] getBytes:&maxValue length:sizeof(2)];
    displayAttr.maxValue = CFSwapInt16BigToHost(maxValue);

    NSRange curValueRange = {8, 2};
    uint16_t curValue = 0;
    [[i2cData subdataWithRange:curValueRange] getBytes:&curValue length:sizeof(2)];
    displayAttr.curValue = CFSwapInt16BigToHost(curValue);

    return displayAttr;
}

// DDC/CI Capabilities Request: 0x83 (length 3), opcode 0xF3, 16-bit offset, checksum. The display answers
// with a Capabilities Reply: source 0x6E, 0x80 | length, opcode 0xE3, the same offset, up to 32 bytes of
// the string, then a checksum (0x50 XOR every byte before it). The host asks again at offset + bytes
// received until a fragment comes back empty.
int readDDCCapabilities(IOAVServiceRef avService, UInt32 chipAddress, char *out, int outSize, IOReturn *err) {
    int length = 0;
    *err = kIOReturnSuccess;

    while (length < outSize - 1) {
        UInt8 request[5] = {0x83, 0xF3, (UInt8)(length >> 8), (UInt8)(length & 0xFF), 0};
        request[4] = 0x6E ^ DEFAULT_INPUT_ADDRESS ^ request[0] ^ request[1] ^ request[2] ^ request[3];

        int received = -1;
        for (int attempt = 1; attempt <= DDC_READ_ATTEMPTS && received < 0; ++attempt) {
            if (attempt > 1) {
                usleep(DDC_RETRY_WAIT);
            }
            usleep(DDC_WAIT);
            if ((*err = IOAVServiceWriteI2C(avService, chipAddress, DEFAULT_INPUT_ADDRESS, request, sizeof(request)))) {
                continue;
            }
            UInt8 reply[DDC_CAPS_FRAGMENT_MAX + 6] = {0};
            usleep(ddcReadWait);
            if ((*err = IOAVServiceReadI2C(avService, chipAddress, DEFAULT_INPUT_ADDRESS, reply, sizeof(reply)))) {
                continue;
            }
            int payload = reply[1] & 0x7F;     // opcode + offset + data
            if (reply[0] != 0x6E || !(reply[1] & 0x80) || reply[2] != 0xE3
                || payload < 3 || payload > DDC_CAPS_FRAGMENT_MAX + 3
                || ((reply[3] << 8) | reply[4]) != length) {
                continue;
            }
            UInt8 checksum = 0x50;
            for (int i = 0; i < payload + 2; ++i) {
                checksum ^= reply[i];
            }
            if (checksum != reply[payload + 2]) {
                continue;
            }
            received = payload - 3;
            if (received > outSize - 1 - length) {
                received = outSize - 1 - length;
            }
            memcpy(out + length, reply + 5, received);
        }

        if (received < 0) {
            out[length] = '\0';
            return -1;
        }
        if (received == 0) {
            break;
        }
        length += received;
    }
    out[length] = '\0';
    return length;
}
