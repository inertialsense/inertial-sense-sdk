/**
 * @file ISComm.c
 * @brief Frames and parses the byte stream on a port, and encodes Inertial Sense binary (ISB) packets.
 *
 * Every port the SDK and the IMX and GPX firmware read is fed through an is_comm_instance_t, whose receive
 * buffer this file scans for the start of a packet. A parser per protocol (ISB, NMEA, u-blox UBX, RTCM3,
 * SPARTN, Sony, Septentrio SBF and replies, NovAtel binary) frames the packet, checks its checksum and
 * hands it to the callback registered for that protocol. A third-party frame is passed on whole: what it
 * carries is interpreted by whoever registered for it, not here. The file also encodes ISB packets for
 * sending and provides the checksums the parsers use.
 *
 * It is plain C and allocates nothing, since the receive buffer belongs to the caller, so the same code
 * builds for the firmware targets and the host SDK. ISComm.h declares the interface and the protocol
 * constants; com_manager routes the packets it finds between ports.
 *
 * @author Walt Johnson on 2018-03-22
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved. See the MIT license text below.
 */

/*
MIT LICENSE

Copyright (c) 2014-2026 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

// #define IS_LOG_LEVEL IS_LOG_LEVEL_MORE_DEBUG
// #define IS_ENABLED_FACILITIES  (IS_LOG_ISCOMM)

#include "core/msg_logger.h"
#include "ISConstants.h"
#include "ISComm.h"

#define PKT_PARSER_TIMEOUT_MS       100   // Set to 0 to disable timeout

// #define DEBUG_PARSE_MSG             (!PLATFORM_IS_EMBEDDED)

typedef union
{
    uint16_t ck;
    struct
    {
        uint8_t a; // Lower 8 bits
        uint8_t b; // Upper 8 bits
    };
} checksum16_u;

const unsigned int g_validBaudRates[IS_BAUDRATE_COUNT] = {
                          // Actual on IMX-5:
    IS_BAUDRATE_10000000, // 10000000
    IS_BAUDRATE_921600,   //   930233 (default baudrate)
    IS_BAUDRATE_460800,   //   462428
    IS_BAUDRATE_230400,   //   230547
    IS_BAUDRATE_115200,
    IS_BAUDRATE_57600,
    IS_BAUDRATE_38400,
    IS_BAUDRATE_19200,
    IS_BAUDRATE_9600
};

/**
* Calculate 24 bit crc used in formats like RTCM3 - note that no bounds checking is done on buffer
* @param buffer the buffer to calculate the CRC for
* @param len the number of bytes to calculate the CRC for
* @return the CRC value
*/
unsigned int calculate24BitCRCQ(const unsigned char* buffer, unsigned int len)
{
    static const unsigned int TABLE_CRC24Q[] =
    {
        0x000000,0x864CFB,0x8AD50D,0x0C99F6,0x93E6E1,0x15AA1A,0x1933EC,0x9F7F17,
        0xA18139,0x27CDC2,0x2B5434,0xAD18CF,0x3267D8,0xB42B23,0xB8B2D5,0x3EFE2E,
        0xC54E89,0x430272,0x4F9B84,0xC9D77F,0x56A868,0xD0E493,0xDC7D65,0x5A319E,
        0x64CFB0,0xE2834B,0xEE1ABD,0x685646,0xF72951,0x7165AA,0x7DFC5C,0xFBB0A7,
        0x0CD1E9,0x8A9D12,0x8604E4,0x00481F,0x9F3708,0x197BF3,0x15E205,0x93AEFE,
        0xAD50D0,0x2B1C2B,0x2785DD,0xA1C926,0x3EB631,0xB8FACA,0xB4633C,0x322FC7,
        0xC99F60,0x4FD39B,0x434A6D,0xC50696,0x5A7981,0xDC357A,0xD0AC8C,0x56E077,
        0x681E59,0xEE52A2,0xE2CB54,0x6487AF,0xFBF8B8,0x7DB443,0x712DB5,0xF7614E,
        0x19A3D2,0x9FEF29,0x9376DF,0x153A24,0x8A4533,0x0C09C8,0x00903E,0x86DCC5,
        0xB822EB,0x3E6E10,0x32F7E6,0xB4BB1D,0x2BC40A,0xAD88F1,0xA11107,0x275DFC,
        0xDCED5B,0x5AA1A0,0x563856,0xD074AD,0x4F0BBA,0xC94741,0xC5DEB7,0x43924C,
        0x7D6C62,0xFB2099,0xF7B96F,0x71F594,0xEE8A83,0x68C678,0x645F8E,0xE21375,
        0x15723B,0x933EC0,0x9FA736,0x19EBCD,0x8694DA,0x00D821,0x0C41D7,0x8A0D2C,
        0xB4F302,0x32BFF9,0x3E260F,0xB86AF4,0x2715E3,0xA15918,0xADC0EE,0x2B8C15,
        0xD03CB2,0x567049,0x5AE9BF,0xDCA544,0x43DA53,0xC596A8,0xC90F5E,0x4F43A5,
        0x71BD8B,0xF7F170,0xFB6886,0x7D247D,0xE25B6A,0x641791,0x688E67,0xEEC29C,
        0x3347A4,0xB50B5F,0xB992A9,0x3FDE52,0xA0A145,0x26EDBE,0x2A7448,0xAC38B3,
        0x92C69D,0x148A66,0x181390,0x9E5F6B,0x01207C,0x876C87,0x8BF571,0x0DB98A,
        0xF6092D,0x7045D6,0x7CDC20,0xFA90DB,0x65EFCC,0xE3A337,0xEF3AC1,0x69763A,
        0x578814,0xD1C4EF,0xDD5D19,0x5B11E2,0xC46EF5,0x42220E,0x4EBBF8,0xC8F703,
        0x3F964D,0xB9DAB6,0xB54340,0x330FBB,0xAC70AC,0x2A3C57,0x26A5A1,0xA0E95A,
        0x9E1774,0x185B8F,0x14C279,0x928E82,0x0DF195,0x8BBD6E,0x872498,0x016863,
        0xFAD8C4,0x7C943F,0x700DC9,0xF64132,0x693E25,0xEF72DE,0xE3EB28,0x65A7D3,
        0x5B59FD,0xDD1506,0xD18CF0,0x57C00B,0xC8BF1C,0x4EF3E7,0x426A11,0xC426EA,
        0x2AE476,0xACA88D,0xA0317B,0x267D80,0xB90297,0x3F4E6C,0x33D79A,0xB59B61,
        0x8B654F,0x0D29B4,0x01B042,0x87FCB9,0x1883AE,0x9ECF55,0x9256A3,0x141A58,
        0xEFAAFF,0x69E604,0x657FF2,0xE33309,0x7C4C1E,0xFA00E5,0xF69913,0x70D5E8,
        0x4E2BC6,0xC8673D,0xC4FECB,0x42B230,0xDDCD27,0x5B81DC,0x57182A,0xD154D1,
        0x26359F,0xA07964,0xACE092,0x2AAC69,0xB5D37E,0x339F85,0x3F0673,0xB94A88,
        0x87B4A6,0x01F85D,0x0D61AB,0x8B2D50,0x145247,0x921EBC,0x9E874A,0x18CBB1,
        0xE37B16,0x6537ED,0x69AE1B,0xEFE2E0,0x709DF7,0xF6D10C,0xFA48FA,0x7C0401,
        0x42FA2F,0xC4B6D4,0xC82F22,0x4E63D9,0xD11CCE,0x575035,0x5BC9C3,0xDD8538
    };

    unsigned int crc = 0;
    for (uint32_t i = 0; i != len; i++)
    {
        crc = ((crc << 8) & 0xFFFFFF) ^ TABLE_CRC24Q[(crc >> 16) ^ buffer[i]];
    }
    return crc;
}

uint16_t is_comm_fletcher16(uint16_t cksum_init, const void* data, uint32_t size)
{
    checksum16_u cksum;
    cksum.ck = cksum_init;
    for (uint32_t i=0; i<size; i++)
    {
        cksum.a += ((uint8_t*)data)[i];
        cksum.b += cksum.a;
    }
    return cksum.ck;
}

uint16_t is_comm_xor16(uint16_t cksum_init, const void* data, uint32_t size)
{
    checksum16_u cksum;
    cksum.ck = cksum_init;
    for (uint32_t i=0; i<size; i++)
    {
        cksum.a ^= ((uint8_t*)data)[i];
        cksum.b ^= cksum.a;
    }
    return cksum.ck;
}

/**
 * @brief Computes the CRC-16-CCITT of a buffer: polynomial 0x1021, initial value 0, most significant bit first.
 *
 * Septentrio SBF blocks carry this CRC. The parser checks a whole block, up to MAX_MSG_SIZE_SBF bytes, in one call when its last byte
 * arrives, and firmware does so within a communications task cycle, so the CRC is advanced a byte at a time from a table rather than a
 * bit at a time. TABLE_CRC_CCITT[n] is the CRC of the single byte n.
 *
 * @param data    the bytes to check
 * @param length  the number of bytes in @p data
 * @return the CRC, 0 for an empty buffer
 */
uint16_t crc_ccitt(const uint8_t *data, size_t length)
{
    static const uint16_t TABLE_CRC_CCITT[256] = {
        0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
        0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
        0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,
        0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
        0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,
        0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
        0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,
        0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
        0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,
        0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
        0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,
        0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
        0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,
        0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
        0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,
        0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
        0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,
        0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
        0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,
        0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
        0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,
        0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
        0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,
        0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
        0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,
        0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
        0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,
        0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
        0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,
        0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
        0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,
        0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
    };

    uint16_t crc = 0;
    for (size_t i = 0; i < length; i++)
    {
        crc = (uint16_t)(crc << 8) ^ TABLE_CRC_CCITT[(crc >> 8) ^ data[i]];
    }
    return crc;
}

/**
* Retrieve the 32 bit unsigned integer value of the specified bits - note that no bounds checking is done on buffer
* @param buffer the buffer containing the bits
* @param pos the start bit position in buffer to read at
* @param len the number of bits to read
* @return the 32 bit unsigned integer value
*/
unsigned int getBitsAsUInt32(const unsigned char* buffer, unsigned int pos, unsigned int len)
{
    unsigned int bits = 0;
    for (unsigned int i = pos; i < pos + len; i++)
    {
        bits = (bits << 1) + ((buffer[i / 8] >> (7 - i % 8)) & 1U);
    }
    return bits;
}

int validateBaudRate(unsigned int baudRate)
{
#if 1   // TODO: Remove after debug.  Used to debug possible cause of GPX no Rx comms.

    // Allow arbitrary baud rates within acceptable range
    if (baudRate >= IS_BAUDRATE_STANDARD_MIN && baudRate <= IS_BAUDRATE_MAX)
    {   // Valid baud rate
        return 0;
    }

#else

    if (baudRate <= IS_BAUDRATE_STANDARD_MAX)
    {   // Valid baudrates for InertialSense hardware
        for (size_t i = 0; i < _ARRAY_ELEMENT_COUNT(g_validBaudRates); i++)
        {
            if (g_validBaudRates[i] == baudRate)
            {
                return 0;
            }
        }
    }
    else if (baudRate <= IS_BAUDRATE_MAX)
    {   // High speed custom baud rates
        return 0;
    }

#endif

    // Invalid baud rate
    return -1;
}

/**
 * @brief Sets buffer to initial state
 *
 * @param c is_comm_instance_t*
 * @return returns the size of the buffer
 */
int is_comm_reset_buffer(is_comm_instance_t* c)
{
    c->parser.state = 0;
    c->rxBuf.head = c->rxBuf.tail = c->rxBuf.scan = c->rxBuf.scanPrior = c->rxBuf.start;
    c->processPkt = NULL;

    return c->rxBuf.size;
}

void is_comm_init(is_comm_instance_t* c, uint8_t *buffer, int bufferSize, pfnIsCommHandler pktHandler)
{
    memset(c, 0, sizeof(is_comm_instance_t));

    // Clear buffer and initialize buffer pointers
    memset(buffer, 0, bufferSize);

    c->rxBuf.size = bufferSize;
    c->rxBuf.start = buffer;
    c->rxBuf.end = buffer + bufferSize;

    is_comm_reset_buffer(c);

    // Set parse enable flags
    c->cb.protocolMask = DEFAULT_PROTO_MASK;

    c->rxPkt.data.ptr = c->rxBuf.start;
    c->rxErrorState = 1;

    c->cb.all = pktHandler;
}

void is_comm_port_init(comm_port_t* port, pfnIsCommHandler pktHandler) {
    if (port && (portType((port_handle_t)port) & PORT_TYPE__COMM)) {
        is_comm_init(&port->comm, port->buffer, sizeof(port->buffer), pktHandler);
    }
}

is_comm_instance_t* is_comm_get_port_instance(port_handle_t port) {
    if (port && (portType((port_handle_t)port) & PORT_TYPE__COMM)) {
        return &COMM_PORT(port)->comm;
    }
    return NULL;
}

/**
 * Registering all handler for given comm instance
 *
 * @return handler on success
 * @return NULL if port invalid
 */
pfnIsCommHandler is_comm_register_all_handler(is_comm_instance_t* comm, pfnIsCommHandler cbHandler) {
    if (!comm)
        return NULL;

    pfnIsCommHandler priorCb = comm->cb.all;
    comm->cb.all = cbHandler;
    return priorCb;
}

/**
 * Registering ISB handler for given comm instance
 *
 * @return handler on success
 * @return NULL if port invalid
 */
pfnIsCommIsbDataHandler is_comm_register_isb_handler(is_comm_instance_t* comm, pfnIsCommIsbDataHandler cbHandler) {
    if (!comm)
        return NULL;

    pfnIsCommIsbDataHandler priorCb = comm->cb.isbData;
    comm->cb.isbData = cbHandler;
    comm->cb.protocolMask |= ENABLE_PROTOCOL_ISB;
    return priorCb;
}

/**
 * Registering ISB handler for given port
 *
 * @return handler on success
 * @return NULL if port invalid
 */
pfnIsCommIsbDataHandler is_comm_register_port_isb_handler(port_handle_t port, pfnIsCommIsbDataHandler cbHandler)
{
    if (port)
        return is_comm_register_isb_handler(&COMM_PORT(port)->comm,  cbHandler);

    return NULL;
}

/**
 * Registers msg handler for specific comm instance and protocol type
 *
 * @return handler on success
 * @return NULL if port invalid
 */
pfnIsCommGenMsgHandler is_comm_register_msg_handler(is_comm_instance_t* comm, int ptype, pfnIsCommGenMsgHandler cbHandler) {
    if (!comm || (ptype < _PTYPE_FIRST_DATA) || (ptype > _PTYPE_LAST_DATA))
        return NULL;

    pfnIsCommGenMsgHandler priorCb = comm->cb.generic[ptype];
    comm->cb.generic[ptype] = cbHandler;
    comm->cb.protocolMask |= (int)(0x01) << ptype;
    return priorCb;
}

/**
 * Registers msg handler for specific port and protocol type
 *
 * @return handler on success
 * @return NULL if port invalid
 */
pfnIsCommGenMsgHandler is_comm_register_port_msg_handler(port_handle_t port, int ptype, pfnIsCommGenMsgHandler cbHandler) {
    if (port)
        return is_comm_register_msg_handler(&COMM_PORT(port)->comm, ptype, cbHandler);

    return NULL;
}

void is_comm_register_callbacks(is_comm_instance_t* c, is_comm_callbacks_t *callbacks) {
    if (callbacks)
        c->cb = *callbacks;
}

void is_comm_register_port_callbacks(port_handle_t port, is_comm_callbacks_t *callbacks) {
    if (port)
        is_comm_register_callbacks(&COMM_PORT(port)->comm, callbacks);
}

void is_comm_enable_protocol(is_comm_instance_t* instance, protocol_type_t ptype) {
    if (instance)
        instance->cb.protocolMask |= (0x01 << ptype);
}

void is_comm_disable_protocol(is_comm_instance_t* instance, protocol_type_t ptype) {
    if (instance)
        instance->cb.protocolMask &= ~(0x01 << ptype);
}

void is_comm_set_protocol_mask(is_comm_instance_t* instance, uint32_t protocolMask) {
    if (instance)
        instance->cb.protocolMask = protocolMask;
}

uint32_t is_comm_get_protocol_mask(is_comm_instance_t* instance) {
    uint32_t protocols = 0;
    if (instance->cb.protocolMask)
        return instance->cb.protocolMask;

    if (instance->cb.isbData) protocols |= _PTYPE_INERTIAL_SENSE_DATA;
    for (int i = _PTYPE_FIRST_DATA ; i < _PTYPE_LAST_DATA; i++) {
        if (instance->cb.generic[i]) protocols |= (0x1 << i);
    }

    return protocols;
}

void setParserStart(is_comm_instance_t* c, pFnProcessPkt processPkt)
{
    is_comm_parser_t *p = &(c->parser);
    p->state = 1;
    c->rxBuf.head = c->rxBuf.scan;
    c->processPkt = processPkt;
}

static inline protocol_type_t reportParseError(is_comm_instance_t* c, eParseErrorType errorType)
{
    if (!c->rxErrorState)
    {
        c->rxErrorState = 1;
        c->rxErrorCount++;
        c->rxErrorType = errorType;
        c->rxErrorTypeCount[errorType]++;
        return _PTYPE_PARSE_ERROR;
    }
    return _PTYPE_NONE;
}

static inline protocol_type_t parseErrorResetState(is_comm_instance_t* c, eParseErrorType errorType)
{
    is_comm_reset_parser(c);
    return reportParseError(c, errorType);
}


static inline void validPacketReset(is_comm_instance_t* c, int pktSize)
{
    c->rxBuf.head = c->rxBuf.head + pktSize;
    c->rxPktCount++;
    c->processPkt = NULL;
    c->rxErrorState = 0;
}

static inline void validPacketFound(is_comm_instance_t* c, int pktSize, int dataSize, uint16_t id)
{
    // Update data pointer and info
    c->rxPkt.size      = pktSize;
    c->rxPkt.data.ptr  = c->rxBuf.head;
    c->rxPkt.data.size = dataSize;
    c->rxPkt.id        = id;
    c->rxPkt.hdr.id    = 0;
    c->rxPkt.offset    = 0;

    validPacketReset(c, pktSize);
}

/**
 * Advance the ISB parser by the byte at rxBuf.scan and classify a packet once it is complete.
 *
 * Installed by the parser when it sees the first ISB preamble byte, and called once for each subsequent
 * byte.  The state machine matches the second preamble byte, reads the header to learn the frame size,
 * and waits for the whole frame.  A complete frame has its size, offset and checksum validated and is
 * copied into rxPkt.  The packet type then selects the result: a SET_DATA or DATA packet is limited to
 * ISB_MAX_DATASET_SIZE, and a GET_DATA packet must carry a valid number of requests (see
 * is_comm_get_data_count()), each no larger than ISB_MAX_DATASET_SIZE.  Any failure resets the parser
 * and records the error.
 *
 * @param v the is_comm_instance_t being parsed
 *
 * @return _PTYPE_NONE while the packet is incomplete, _PTYPE_INERTIAL_SENSE_DATA, _PTYPE_INERTIAL_SENSE_CMD
 *         or _PTYPE_INERTIAL_SENSE_ACK for a valid packet, or _PTYPE_PARSE_ERROR for an invalid one
 */
static protocol_type_t processIsbPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes = 0;

    switch (p->state)
    {
        case 0:
            if (*(c->rxBuf.scan) == PSC_ISB_PREAMBLE_BYTE1)
            {
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:
            if (*(c->rxBuf.scan) == PSC_ISB_PREAMBLE_BYTE2)
            {   // Found complete preamble
                p->state++;
                return _PTYPE_NONE;
            }
            // Invalid preamble - Reset state
            return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);

        case 2:        // Wait for packet header
            numBytes = (int)(c->rxBuf.scan - c->rxBuf.head);
            if (numBytes < (int)(sizeof(packet_hdr_t)-1))
            {
                return _PTYPE_NONE;
            }
            p->state++;

            // Parse header
            packet_buf_t *isbPkt = (packet_buf_t*)(c->rxBuf.head);
            uint32_t frameSize = sizeof(packet_hdr_t) + isbPkt->hdr.payloadSize + 2;    // Header + payload + footer (checksum); checked before narrowing into p->size
            if (frameSize > MAX_MSG_SIZE_ISB)
            {   // Invalid size
                return parseErrorResetState(c, EPARSE_INVALID_SIZE);
            }
            p->size = (uint16_t)frameSize;
            return _PTYPE_NONE;

        default:    // Wait for entire packet
            numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
            if (numBytes < (int)(p->size))
            {
                return _PTYPE_NONE;
            }
            // Found packet end
            break;
    }

    // Reset state
    p->state = 0;

    // Validate checksum
    packet_buf_t *isbPkt = (packet_buf_t*)(c->rxBuf.head);
    if (isbPkt->hdr.payloadSize > MAX_MSG_SIZE_ISB)
        return parseErrorResetState(c, EPARSE_INVALID_SIZE);
    if ((isbPkt->hdr.flags & ISB_FLAGS_PAYLOAD_W_OFFSET) &&
        (isbPkt->payload.offset + isbPkt->hdr.payloadSize > MAX_MSG_SIZE_ISB))
        return parseErrorResetState(c, EPARSE_INVALID_HEADER);

    uint16_t payloadSize = isbPkt->hdr.payloadSize;
    uint8_t *payload = c->rxBuf.head + sizeof(packet_hdr_t);
    checksum16_u *cksum = (checksum16_u*)(payload + payloadSize);
    int bytes_cksum = p->size - 2;
    uint16_t calcCksum = is_comm_isb_checksum16(0, c->rxBuf.head, bytes_cksum);
    if (cksum->ck != calcCksum)
    {   // Invalid checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    validPacketReset(c, numBytes);

    packet_t *pkt = &(c->rxPkt);

    // Header
    pkt->hdr.preamble      = isbPkt->hdr.preamble;
    pkt->hdr.flags         = isbPkt->hdr.flags;
    pkt->id = pkt->hdr.id  = isbPkt->hdr.id;
    pkt->hdr.payloadSize   = payloadSize;

    // Payload
    if (pkt->hdr.flags & ISB_FLAGS_PAYLOAD_W_OFFSET)
    {   // Offset is first two bytes in payload
        pkt->data.size     = (payloadSize < 2 ? 0 : payloadSize - 2);
        pkt->data.ptr      = (pkt->data.size ? payload+2 : NULL);    // Data starts after offset if data size is non-zero
        pkt->offset        = *((uint16_t*)payload);
        pkt->dataHdr.size  = pkt->data.size;        // rxPkt.hdr.payloadSize and rxPkt.dataHdr.size share same memory.  Remove offset size from payload/data size.
    }
    else
    {   // No offset
        pkt->data.size     = payloadSize;
        pkt->data.ptr      = (payloadSize ? payload : NULL);
        pkt->offset        = 0;
    }

    // Footer
    pkt->checksum = cksum->ck;
    pkt->size = p->size;

    c->ackNeeded = 0;

    uint8_t ptype = pkt->hdr.flags & PKT_TYPE_MASK;
    switch (ptype)
    {
    case PKT_TYPE_SET_DATA:
    case PKT_TYPE_DATA:
        // Validate data size
        if (pkt->data.size <= ISB_MAX_DATASET_SIZE)
        {
            if (ptype==PKT_TYPE_SET_DATA)
            {   // acknowledge valid data received
                c->ackNeeded = PKT_TYPE_ACK;
            }

            return _PTYPE_INERTIAL_SENSE_DATA;
        }
        else
        {   // negative acknowledge data received
            c->ackNeeded = PKT_TYPE_NACK;
        }
        break;

    case PKT_TYPE_GET_DATA:
        {
            const p_data_get_t *get = (const p_data_get_t*)pkt->data.ptr;
            uint32_t count = is_comm_get_data_count(pkt->data.size);
            uint32_t i = 0;
            // Validate the data size of every request
            while (i < count && get[i].size <= ISB_MAX_DATASET_SIZE)
            {
                i++;
            }
            if (count && i == count)
            {
                return _PTYPE_INERTIAL_SENSE_CMD;
            }
        }
        break;

    case PKT_TYPE_STOP_BROADCASTS_ALL_PORTS:
    case PKT_TYPE_STOP_DID_BROADCAST:
    case PKT_TYPE_STOP_BROADCASTS_CURRENT_PORT:
        return _PTYPE_INERTIAL_SENSE_CMD;
    case PKT_TYPE_ACK:
    case PKT_TYPE_NACK:
        return _PTYPE_INERTIAL_SENSE_ACK;
    }

    // Invalid data type
    return parseErrorResetState(c, EPARSE_INVALID_DATATYPE);
}

static protocol_type_t processNmeaPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes = 0;

    switch (p->state)
    {
        case 0: // Find start
            if (*(c->rxBuf.scan) == PSC_NMEA_START_BYTE)
            {   // Found
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:    // Find byte before end
            if (*(c->rxBuf.scan) == PSC_NMEA_PRE_END_BYTE)
            {     // Found
                p->state++;
            }
            else
            {
                numBytes = (int)(c->rxBuf.scan - c->rxBuf.head);
                if (numBytes > MAX_MSG_SIZE_NMEA)
                {   // Exceeds max length
                    return parseErrorResetState(c, EPARSE_INVALID_SIZE);
                }
            }
            return _PTYPE_NONE;

        case 2:        // Wait for LF end byte
            if (*(c->rxBuf.scan) != PSC_NMEA_END_BYTE)
            {   // Invalid end
                return parseErrorResetState(c, EPARSE_MISSING_EOS_MARKER);
            }
            // Found packet end
            break;
    }

    // Reset state
    p->state = 0;

    // Validate length
    numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
    if (numBytes < 8)
    {   // Packet length too short
        return parseErrorResetState(c, EPARSE_INCOMPLETE_PACKET);
    }

    // Validate checksum
    uint8_t tmp = *(c->rxBuf.scan-1);    // Backup value
    *(c->rxBuf.scan-1) = 0;                // Null terminate hex string for strtol()
    int msgChecksum = (int)strtol((const char*)c->rxBuf.scan-3, NULL, 16);
    *(c->rxBuf.scan-1) = tmp;            // Restore value
    int calChecksum = 0;
    for (uint8_t* ptr = c->rxBuf.head + 1, *ptrEnd = c->rxBuf.scan - 4; ptr < ptrEnd; ptr++)
    {
        calChecksum ^= (int)*ptr;
    }
    if (msgChecksum != calChecksum)
    {   // Invalid checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    validPacketFound(c, numBytes, numBytes, getNmeaMsgId(c->rxBuf.head, numBytes));

    return _PTYPE_NMEA;
}

/**
 * @brief Processes Septentrio Reply Pkt
 * 
 * @param v 
 * @return protocol_type_t 
 */
static protocol_type_t processSeptentrioReplyPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes;

    switch (p->state)
    {
    case 0:	// Find start
        if (*(c->rxBuf.scan) == SEPT_PROTO_START_BYTE)
        {	// Found
            p->state++;
        }
        return _PTYPE_NONE;

    case 1: // Find byte before end
        if (*(c->rxBuf.scan) == SEPT_REPLY_PRE_END_BYTE)
        {   // Found
            p->state++;
        }
        else
        {
            numBytes = (int)(c->rxBuf.scan - c->rxBuf.head);
            if (numBytes > MAX_MSG_SIZE_NMEA)
            {	// Exceeds max length
                return parseErrorResetState(c, EPARSE_INVALID_SIZE);
            }
        }
        return _PTYPE_NONE;

    case 2:		// Wait for LF end byte
        if (*(c->rxBuf.scan) != SEPT_REPLY_END_BYTE)
        {	// Invalid end
            return parseErrorResetState(c, EPARSE_MISSING_EOS_MARKER);
        }
        // Found packet end
        break;
    }

    // Reset state
    p->state = 0;

    // Validate length
    numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
    if (numBytes < 8)
    {	// Packet length too short
        return parseErrorResetState(c, EPARSE_INCOMPLETE_PACKET);
    }

    // Note: Septentrio reply messages ($Reply:...\r\n) do not contain NMEA-style checksums.
    // Packet validity is established by the '$R' preamble and '\r\n' terminator alone.

    /////////////////////////////////////////////////////////
    // Valid packet found - Populate rxPkt
    validPacketFound(c, numBytes, numBytes, getNmeaMsgId(c->rxBuf.head, numBytes));

    return _PTYPE_SEPTENTRIO_REPLY;
}

/**
 * @brief Processes Septentrio SBF packets
 * 
 * @param v 
 * @return protocol_type_t 
 */
static protocol_type_t processSeptentrioSBFPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes;

    switch (p->state)
    {
    case 0: // for first preamble byte '$'
        if (*(c->rxBuf.scan) == SEPT_PROTO_START_BYTE)
        {
            p->state++;
        }
        return _PTYPE_NONE;

    case 1: // for second preamble byte '@' 
        if (*(c->rxBuf.scan) == SEPT_SBF_PREAMBLE_BYTE2)
        {	// Found complete preamble
            p->state++;
            return _PTYPE_NONE;
        }
        // Invalid preamble - Reset state
        return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);

    case 2: // for length to come in
        numBytes = (int)(c->rxBuf.scan - c->rxBuf.head);
        if (numBytes < (int)(sizeof(sept_pkt_hdr_t)))
        {
            return _PTYPE_NONE;
        }
        p->state++;

        // Parse header
        sept_pkt_hdr_t *sepPkt = (sept_pkt_hdr_t*)(c->rxBuf.head);
        p->size = sepPkt->payloadSize;
        if (p->size > MAX_MSG_SIZE_SBF || p->size > c->rxBuf.size || p->size < 4 || (p->size & 0x3))
        {	// Invalid size: SBF block lengths are always a multiple of 4
            return parseErrorResetState(c, EPARSE_INVALID_SIZE);
        }
        return _PTYPE_NONE;

    default:	// Wait for entire packet
        numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;  // +1: inclusive count; scan lands ON last byte
        if (numBytes < (int)(p->size))
        {
            return _PTYPE_NONE;
        }

        // Found packet end
        break;
    }

    // Reset state
    p->state = 0;

    // Validate checksum
    sept_pkt_hdr_t *sepPkt = (sept_pkt_hdr_t*)(c->rxBuf.head);
    uint16_t calcCksum = crc_ccitt((uint8_t*)&sepPkt->msgID, (sepPkt->payloadSize-4));

    if (sepPkt->crc != calcCksum)
    {	// Invalid checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    // Use validPacketFound (not validPacketReset) to set rxPkt.data.ptr for the callback
    validPacketFound(c, numBytes, numBytes, sepPkt->msgID & 0x1FFF);

    return _PTYPE_SEPTENTRIO_SBF;
}

static protocol_type_t processPreAsciiPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);

    switch (p->state)
    {
        case 0:	// Find start
            // 
            if (*(c->rxBuf.scan) == PSC_PRE_ASCII_START_BYTE)
            {	// Found pre ASCII start byte
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:	// Find byte before end
        {
            // '$' is at scan-1; save it so we can restore head after setParserStart moves it
            uint8_t* pktStart = c->rxBuf.scan - 1;

            if (*(c->rxBuf.scan) == SEPT_SBF_PREAMBLE_BYTE2)
            { 	// Found Septentrio SBF second preamble byte '$@'
                setParserStart(c, processSeptentrioSBFPkt);
            }
            else if (*(c->rxBuf.scan) == SEPT_REPLY_BYTE2)
            {   // Found Septentrio reply second byte '$R'
                setParserStart(c, processSeptentrioReplyPkt);
            }
            else
            {   // Assume NMEA packet
                setParserStart(c, processNmeaPkt);
            }

            // setParserStart sets head = scan (second byte); restore to '$' so the full
            // packet (including the preamble byte) is included in head..scan range
            c->rxBuf.head = pktStart;

            // make single recursive call to process based on new parser packet
            return c->processPkt(c);
        }
    }

    return parseErrorResetState(c, EPARSE_MISSING_EOS_MARKER);	// Invalid end of packet
}

enum
{
    UBX_PARSE_STATE_PREAMBLE    = 1,
    UBX_PARSE_STATE_CLASS_ID    = 2,
    UBX_PARSE_STATE_MSG_ID      = 3,
    UBX_PARSE_STATE_LENGTH_1    = 4,
    UBX_PARSE_STATE_LENGTH_2    = 5,
};

static protocol_type_t processUbloxPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes = 0;

    switch (p->state)
    {
    case 0:
        if (*(c->rxBuf.scan) == UBLOX_START_BYTE1)
        {
            p->state++;
        }
        return _PTYPE_NONE;

    case 1:
        if (*(c->rxBuf.scan) == UBLOX_START_BYTE2)
        {   // Found complete preamble
            p->state++;
        }
        else
        {   // Invalid preamble - Reset state
            return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);
        }
        return _PTYPE_NONE;

    case 2:        // Wait for packet header
        if ((int)(c->rxBuf.scan - c->rxBuf.head) < (int)(sizeof(ubx_pkt_hdr_t)-1))
        {
            return _PTYPE_NONE;
        }

        // Parse header
        ubx_pkt_hdr_t *hdr = (ubx_pkt_hdr_t*)(c->rxBuf.head);
        uint32_t frameSize = sizeof(ubx_pkt_hdr_t) + hdr->payloadSize + 2;    // Header + payload + footer (checksum); checked before narrowing into p->size
        if (frameSize > MAX_MSG_SIZE_UBX || frameSize > (uint32_t)c->rxBuf.size)
        {   // Invalid size
            return parseErrorResetState(c, EPARSE_INVALID_SIZE);
        }
        p->size = (uint16_t)frameSize;
        p->state++;
        return _PTYPE_NONE;

    default:    // Wait for end of packet
        numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
        if (numBytes < p->size)
        {
            return _PTYPE_NONE;
        }
        // Found packet end
        break;
    }

    // Reset state
    p->state = 0;

    // Validate checksum
    uint16_t pktChecksum = *((uint16_t*)(c->rxBuf.scan - 1));
    uint8_t* cksum_start = c->rxBuf.head + 2;
    uint8_t* cksum_end   = c->rxBuf.scan - 1;
    uint32_t cksum_size  = (uint32_t)(cksum_end - cksum_start);
    checksum16_u cksum;
    cksum.ck = is_comm_fletcher16(0, cksum_start, cksum_size);
    if (pktChecksum != cksum.ck)
    {   // Invalid checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    validPacketFound(c, numBytes, p->size, c->rxBuf.head[2]);

    return _PTYPE_UBLOX;
}

static protocol_type_t processRtcm3Pkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes = 0;

    switch (p->state)
    {
        case 0:        // Find start
            if (*(c->rxBuf.scan) == RTCM3_START_BYTE)
            {   // Found start
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:        // Wait for packet header
            p->state++;
            return _PTYPE_NONE;

        case 2:
            p->size = (int)getBitsAsUInt32(c->rxBuf.head, 14, 10) + 6;        // Header + payload + footer (checksum)
            p->state++;

            // Validate packet length
            if (p->size > MAX_MSG_SIZE_RTCM || p->size > c->rxBuf.size - 6)
            {   // Corrupt data
                return parseErrorResetState(c, EPARSE_INCOMPLETE_PACKET);
            }
            return _PTYPE_NONE;

        default:    // Wait for end of packet
            numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
            if (numBytes < p->size)
            {
                return _PTYPE_NONE;
            }

            // Found packet end
            break;
    }

    // Reset state
    p->state = 0;

    // Validate checksum - len without 3 crc bytes
    int lenWithoutCrc = (int)(p->size - 3);
    uint32_t actualCRC = calculate24BitCRCQ(c->rxBuf.head, lenWithoutCrc);
    uint32_t correctCRC = getBitsAsUInt32(c->rxBuf.head + lenWithoutCrc, 0, 24);

    if (actualCRC != correctCRC)
    {   // Invalid checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    validPacketFound(c, numBytes, p->size, RTCM3_MSG_ID(c->rxBuf.head));

    return _PTYPE_RTCM3;
}

static const uint8_t u8CRC_4_TABLE[] = {
    0x00U, 0x0BU, 0x05U, 0x0EU, 0x0AU, 0x01U, 0x0FU, 0x04U,
    0x07U, 0x0CU, 0x02U, 0x09U, 0x0DU, 0x06U, 0x08U, 0x03U,
    0x0EU, 0x05U, 0x0BU, 0x00U, 0x04U, 0x0FU, 0x01U, 0x0AU,
    0x09U, 0x02U, 0x0CU, 0x07U, 0x03U, 0x08U, 0x06U, 0x0DU,
    0x0FU, 0x04U, 0x0AU, 0x01U, 0x05U, 0x0EU, 0x00U, 0x0BU,
    0x08U, 0x03U, 0x0DU, 0x06U, 0x02U, 0x09U, 0x07U, 0x0CU,
    0x01U, 0x0AU, 0x04U, 0x0FU, 0x0BU, 0x00U, 0x0EU, 0x05U,
    0x06U, 0x0DU, 0x03U, 0x08U, 0x0CU, 0x07U, 0x09U, 0x02U,
    0x0DU, 0x06U, 0x08U, 0x03U, 0x07U, 0x0CU, 0x02U, 0x09U,
    0x0AU, 0x01U, 0x0FU, 0x04U, 0x00U, 0x0BU, 0x05U, 0x0EU,
    0x03U, 0x08U, 0x06U, 0x0DU, 0x09U, 0x02U, 0x0CU, 0x07U,
    0x04U, 0x0FU, 0x01U, 0x0AU, 0x0EU, 0x05U, 0x0BU, 0x00U,
    0x02U, 0x09U, 0x07U, 0x0CU, 0x08U, 0x03U, 0x0DU, 0x06U,
    0x05U, 0x0EU, 0x00U, 0x0BU, 0x0FU, 0x04U, 0x0AU, 0x01U,
    0x0CU, 0x07U, 0x09U, 0x02U, 0x06U, 0x0DU, 0x03U, 0x08U,
    0x0BU, 0x00U, 0x0EU, 0x05U, 0x01U, 0x0AU, 0x04U, 0x0FU,
    0x09U, 0x02U, 0x0CU, 0x07U, 0x03U, 0x08U, 0x06U, 0x0DU,
    0x0EU, 0x05U, 0x0BU, 0x00U, 0x04U, 0x0FU, 0x01U, 0x0AU,
    0x07U, 0x0CU, 0x02U, 0x09U, 0x0DU, 0x06U, 0x08U, 0x03U,
    0x00U, 0x0BU, 0x05U, 0x0EU, 0x0AU, 0x01U, 0x0FU, 0x04U,
    0x06U, 0x0DU, 0x03U, 0x08U, 0x0CU, 0x07U, 0x09U, 0x02U,
    0x01U, 0x0AU, 0x04U, 0x0FU, 0x0BU, 0x00U, 0x0EU, 0x05U,
    0x08U, 0x03U, 0x0DU, 0x06U, 0x02U, 0x09U, 0x07U, 0x0CU,
    0x0FU, 0x04U, 0x0AU, 0x01U, 0x05U, 0x0EU, 0x00U, 0x0BU,
    0x04U, 0x0FU, 0x01U, 0x0AU, 0x0EU, 0x05U, 0x0BU, 0x00U,
    0x03U, 0x08U, 0x06U, 0x0DU, 0x09U, 0x02U, 0x0CU, 0x07U,
    0x0AU, 0x01U, 0x0FU, 0x04U, 0x00U, 0x0BU, 0x05U, 0x0EU,
    0x0DU, 0x06U, 0x08U, 0x03U, 0x07U, 0x0CU, 0x02U, 0x09U,
    0x0BU, 0x00U, 0x0EU, 0x05U, 0x01U, 0x0AU, 0x04U, 0x0FU,
    0x0CU, 0x07U, 0x09U, 0x02U, 0x06U, 0x0DU, 0x03U, 0x08U,
    0x05U, 0x0EU, 0x00U, 0x0BU, 0x0FU, 0x04U, 0x0AU, 0x01U,
    0x02U, 0x09U, 0x07U, 0x0CU, 0x08U, 0x03U, 0x0DU, 0x06U
};

static uint8_t computeCrc4Ccitt(const uint8_t *buf, const uint32_t numBytes)
{
    // Initialize local variables
    uint8_t tableRemainder = 0;
    uint8_t remainder = 0; // Initial remainder

    // Compute the CRC value
    // Divide each byte of the message by the corresponding polynomial
    for (uint32_t ctr = 0; ctr < numBytes; ctr++)
    {
        tableRemainder = buf[ctr] ^ remainder;
        remainder = u8CRC_4_TABLE[tableRemainder];
    }

    return remainder & 0x0FU;
}

static protocol_type_t processSonyByte(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes = 0;
    uint8_t checksum = 0;

    switch (p->state)
    {
        case 0:// Find start
            if (*(c->rxBuf.scan) == SONY_START_BYTE)
            {   // Found start
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:        // Wait for header
            if ((int)(c->rxBuf.scan - c->rxBuf.head) < (int)(sizeof(sony_pkt_hdr_t)-1))
            {
                return _PTYPE_NONE;
            }

            // Validate header checksum
            sony_pkt_hdr_t *hdr = (sony_pkt_hdr_t *)(c->rxBuf.head);
            checksum = 0;
            for (size_t i = 0; i < 4; i++)
            {
                checksum += c->rxBuf.head[i];
            }
            if (checksum != hdr->fcsh || hdr->dataSize > MAX_MSG_SIZE_SONY || hdr->dataSize > c->rxBuf.size)
            {   // Invalid header - Reset state
                return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);
            }

            // Valid header
            p->size = hdr->dataSize + 6;        // header(4) + FCSH/headerChecksum(1) + data(n) + FCSD/dataChecksum(1)
            p->state++;
            return _PTYPE_NONE;

        default:    // Wait for end of packet
            numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
            if (numBytes < (int)(p->size))
            {
                return _PTYPE_NONE;
            }
            // Found packet end
            break;
    }

    // Reset state
    p->state = 0;

    // Validate data checksum
    sony_pkt_hdr_t *hdr = (sony_pkt_hdr_t *)(c->rxBuf.head);
    checksum = 0;
    uint8_t *ptr = c->rxBuf.head + sizeof(sony_pkt_hdr_t);
    for (size_t i = 0; i < hdr->dataSize; i++)
    {
        checksum += ptr[i];
    }

    if (checksum != c->rxBuf.scan[0])
    {   // Invalid data checksum
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    /////////////////////////////////////////////////////////
    // Valid packet found - Checksum passed - Populate rxPkt
    validPacketFound(c, numBytes, p->size, c->rxBuf.head[3]);

    return _PTYPE_SONY;
}

/**
 * Computes the CRC-32 that ends a NovAtel binary frame.
 *
 * The reflected polynomial 0xEDB88320 with an initial value of 0 and no final XOR, computed bit by bit
 * so that it needs no table.
 *
 * @param data    the bytes to check: the frame from its first sync byte to the end of its body
 * @param length  the number of bytes
 * @return the CRC-32 of @p data
 */
static uint32_t crc32Novatel(const uint8_t* data, size_t length)
{
    uint32_t crc = 0;
    for (size_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return crc;
}

/**
 * Frames a NovAtel binary message: a log, or the receiver's response to a binary command.
 *
 * Called for each byte once NOVATEL_SYNC_BYTE1 starts a frame. The three sync bytes are matched, then the
 * header and message lengths are read from the frame's leading fields and the frame is rejected if it
 * would exceed MAX_MSG_SIZE_NOVATEL or the receive buffer. Once the whole frame has arrived its CRC-32 is
 * checked. The packet handed on is the whole frame, header included, with the frame's message ID as its
 * ID; nothing in the header or body is interpreted beyond the lengths.
 *
 * @param v  the is_comm_instance_t parsing the stream
 * @return _PTYPE_NOVATEL when a valid frame is complete, _PTYPE_PARSE_ERROR on a bad preamble, length or
 *         CRC, otherwise _PTYPE_NONE
 */
static protocol_type_t processNovatelPkt(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);
    int numBytes;

    switch (p->state)
    {
    case 0: // first sync byte
        if (*(c->rxBuf.scan) == NOVATEL_SYNC_BYTE1)
        {
            p->state++;
        }
        return _PTYPE_NONE;

    case 1: // second sync byte
        if (*(c->rxBuf.scan) == NOVATEL_SYNC_BYTE2)
        {
            p->state++;
            return _PTYPE_NONE;
        }
        return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);

    case 2: // third sync byte
        if (*(c->rxBuf.scan) == NOVATEL_SYNC_BYTE3)
        {
            p->state++;
            return _PTYPE_NONE;
        }
        return parseErrorResetState(c, EPARSE_INVALID_PREAMBLE);

    case 3: // the leading fields, through the message length
    {
        numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
        if (numBytes < (int)sizeof(novatel_pkt_hdr_t))
        {
            return _PTYPE_NONE;
        }

        const novatel_pkt_hdr_t* hdr = (const novatel_pkt_hdr_t*)(c->rxBuf.head);
        if (hdr->headerLength < sizeof(novatel_pkt_hdr_t))
        {
            return parseErrorResetState(c, EPARSE_INVALID_SIZE);
        }
        uint32_t frameSize = (uint32_t)hdr->headerLength + hdr->messageLength + 4;    // header, body, CRC-32
        if (frameSize > MAX_MSG_SIZE_NOVATEL || frameSize > c->rxBuf.size)
        {
            return parseErrorResetState(c, EPARSE_INVALID_SIZE);
        }
        p->size = (uint16_t)frameSize;
        p->state++;
        return _PTYPE_NONE;
    }

    default: // the rest of the frame
        numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
        if (numBytes < (int)(p->size))
        {
            return _PTYPE_NONE;
        }
        break;
    }

    // Reset state
    p->state = 0;

    const uint8_t* frame = c->rxBuf.head;
    const uint8_t* crcBytes = frame + numBytes - 4;
    uint32_t rxCrc = (uint32_t)crcBytes[0] | ((uint32_t)crcBytes[1] << 8) | ((uint32_t)crcBytes[2] << 16) | ((uint32_t)crcBytes[3] << 24);
    if (crc32Novatel(frame, (size_t)numBytes - 4) != rxCrc)
    {
        return parseErrorResetState(c, EPARSE_INVALID_CHKSUM);
    }

    validPacketFound(c, numBytes, numBytes, ((const novatel_pkt_hdr_t*)frame)->messageId);

    return _PTYPE_NOVATEL;
}

/**
 * Called once the SPARTN header has been read and the remaining length is known: rejects a frame
 * larger than MAX_MSG_SIZE_SPARTN or the receive buffer, otherwise counts down the remaining payloadLen bytes.
 */
static protocol_type_t startSpartnPayload(is_comm_instance_t* c, uint16_t payloadLen)
{
    uint32_t frameSize = (uint32_t)(c->rxBuf.scan - c->rxBuf.head) + 1 + payloadLen;    // Header read so far + remaining payload
    if (frameSize > MAX_MSG_SIZE_SPARTN || frameSize > c->rxBuf.size)
    {   // Invalid size
        return parseErrorResetState(c, EPARSE_INVALID_SIZE);
    }

    c->parser.state = -((int32_t)payloadLen);
    return _PTYPE_NONE;
}

static protocol_type_t processSpartnByte(void* v)
{
    is_comm_instance_t* c = (is_comm_instance_t*)v;
    is_comm_parser_t* p = &(c->parser);

    switch (p->state)
    {
        case 0:
            if (*(c->rxBuf.scan) == SPARTN_START_BYTE)
            {
                p->state++;
            }
            return _PTYPE_NONE;

        case 1:
        case 2:
        // case 3 is below this to catch bad CRCs before any more is parsed. Can be adapted to filter messages later.
        case 4:
        case 5:
        case 6:
            p->state++;
            break;

        case 3: {
            // Check length and header CRC4
            const uint8_t dbuf[3] = { c->rxBuf.head[1], c->rxBuf.head[2], c->rxBuf.head[3] & 0xF0 };
            uint8_t calc = computeCrc4Ccitt(dbuf, 3);
            if ((c->rxBuf.head[3] & 0x0F) != calc)
            {      // Invalid header - Reset state
                return parseErrorResetState(c, EPARSE_INVALID_HEADER);
            }

            p->state++;
        } break;

        case 7:            // byte 7 (8th byte) is minimum header, but depending on what bits are set...
        case 8:
        case 9:
        case 10:
        case 11: {        // we may need to parse up to byte 11 (12th byte) to get the timestamp and encryption length
            uint16_t payloadLen = ((((uint16_t)(c->rxBuf.head[1]) & 0x01) << 9) |
                            (((uint16_t)(c->rxBuf.head[2])) << 1) |
                            ((c->rxBuf.head[3] & 0x80) >> 7)) & 0x3FF;

            // Variable length CRC {0x0, 0x1, 0x2, 0x3} = {1, 2, 3, 4}bytes - appears at end of message
            payloadLen += (((c->rxBuf.head[3] >> 4) & 0x03) + 1);

            uint8_t extendedTs = c->rxBuf.head[4] & 0x08;
            uint8_t encrypt = c->rxBuf.head[3] & 0x40;
            uint8_t *encryptPtr = NULL;

            if (extendedTs)
            {   // Timestamp is 32 bit
                if (!encrypt && p->state == 9)
                {   // Encryption is disabled, we are ready to go to payload bytes
                    return startSpartnPayload(c, payloadLen);
                }
                else if (encrypt && p->state == 11)
                {   // Encryption is ENABLED, and we have all the bytes we need to compute the length of payload
                    encryptPtr = &c->rxBuf.head[10];
                    // Don't break yet; continue to calculate encryption
                }
                else
                {   // Not ready yet
                    p->state++;
                    break;
                }
            }
            else
            {   // Timestamp is 16 bit
                if (!encrypt && p->state == 7)
                {   // Encryption is disabled, we are ready to go to payload bytes
                    return startSpartnPayload(c, payloadLen);
                }
                else if (encrypt && p->state == 9)
                {   // Encryption is ENABLED, and we have all the bytes we need to compute the length of payload
                    encryptPtr = &c->rxBuf.head[8];
                    // Don't break yet; continue to calculate encryption
                }
                else
                {   // Not ready yet
                    p->state++;
                    break;
                }
            }

            // Add encryption authentication bytes
            if (encryptPtr)
            {   // If the message contains an embedded authentication sequence, add the length
                if (((encryptPtr[1] >> 3) & 0x07) > 1)
                {
                    switch(encryptPtr[1] & 0x07)
                    {
                        case 0: payloadLen += 8; break;
                        case 1: payloadLen += 12; break;
                        case 2: payloadLen += 16; break;
                        case 3: payloadLen += 32; break;
                        case 4: payloadLen += 64; break;
                        default: break;
                    }
                }
            }
            else
            {   // Invalid data
                return parseErrorResetState(c, EPARSE_INVALID_PAYLOAD);
            }

            return startSpartnPayload(c, payloadLen);
        }


        default:
            p->state++;

            if (p->state == 0)
            {   // Valid packet

                p->state = 0;

                /////////////////////////////////////////////////////////
                // Valid packet found - Checksum passed - Populate rxPkt
                int numBytes = (int)(c->rxBuf.scan - c->rxBuf.head) + 1;
                validPacketFound(c, numBytes, numBytes, 0);

                return _PTYPE_SPARTN;
            }
            else if (p->state > 0)
            {   // corrupt data or bad state
                return parseErrorResetState(c, EPARSE_INVALID_PAYLOAD);
            }

            break;
    }

    return _PTYPE_NONE;
}

/**
 * Move a buffer of data from src to dest.  This function is used to move data between buffers
 * that are not aligned to 32-bit boundaries.  Equivalent to memmove() but more efficient on
 * 32-bit processors.  Requires src and dest do not overlap such that dest will overwrite src
 * data not yet copied (i.e. ideal use is dest < src).
 * @param dest the destination buffer
 * @param src the source buffer
 * @param size the number of bytes to move
 */
void move_buffer_32bit(void* dest, void* src, size_t size)
{
    uint32_t* dest32 = (uint32_t*)dest;
    uint32_t* src32 = (uint32_t*)src;

    size_t size32 = size>>2;
    size_t remaining = size&0x3;

    // Copy 32-bit chunks
    for (size_t i = 0; i < size32; i++)
    {
        dest32[i] = src32[i];
    }

    // Copy remaining bytes
    uint8_t* dest8 = (uint8_t*)(dest32 + size32);
    uint8_t* src8 = (uint8_t*)(src32 + size32);

    for (size_t i = 0; i < remaining; i++)
    {
        dest8[i] = src8[i];
    }
}

/**
 *            *** MAKE SURE YOU UNDERSTAND THIS FUNCTION BEFORE YOU USE IT ***
 *
 * Manages the comm_instance_t buffer pointers and returns the amount of free space in the buffer.
 * This function should be called before adding data to the is_comm buffer and calling
 * is_comm_parse_timeout() or related parse functions.
 * - Reset buffer pointers to the start of the buffer if 1.) parsing is done or 2.) the buffer is full.
 * - Free up buffer space by shifting partial/incomplete packets to the beginning of the buffer.
 * @param c the comm instance associated with the port
 * @return the number of free bytes available in the buffer
 */
int is_comm_free(is_comm_instance_t* c)
{
    is_comm_buffer_t *buf = &(c->rxBuf);

    int bytesFree = (int)(buf->end - buf->tail);

    // If the buffer contains any data
    if (bytesFree < (int)(buf->size))
    {   // Buffer contains data
        if (c->processPkt != NULL)
        {   // Currently parsing a packet
            if (buf->head != buf->start)
            {   // Data is not at the beginning of the buffer. Move current parse to the front.
                int shift = (int)(buf->head - buf->start);
                // Shift current data to start of buffer

                // memmove(buf->start, buf->head, buf->tail - buf->head);
                move_buffer_32bit(buf->start, buf->head, buf->tail - buf->head);    // Use instead of memmove() for efficiency on 32-bit processors

                buf->head = buf->start;
                buf->tail -= shift;
                buf->scan -= shift;

                // Re-calculate free byte count
                bytesFree = (int)(buf->end - buf->tail);
            }
            else if (bytesFree == 0)
            {   // The current packet if too big to parse. Clear buffer and reset pointers.
                reportParseError(c, EPARSE_RXBUFFER_FLUSHED);
                return is_comm_reset_buffer(c);
            }
        }
        else
        {   // Not currently parsing a packet
            if (buf->scan >= buf->tail) // No data left to scan in buffer. RESET pointers to start of the buffer.
                 return is_comm_reset_buffer(c);
        }
    }

    return bytesFree;
}

protocol_type_t is_comm_parse_byte_timeout(is_comm_instance_t* c, uint8_t byte, uint32_t timeMs)
{
    // Reset buffer if needed.  is_comm_free() modifies comm->rxBuf pointers, call it before using comm->rxBuf.tail.
    if (is_comm_free(c) <= 0)
    {   // Still no room: the buffer is full of not-yet-scanned data and no packet is in progress, which is_comm_free()
        // does not reclaim.  Flush it rather than write the byte past rxBuf.end.
        reportParseError(c, EPARSE_RXBUFFER_FLUSHED);
        is_comm_reset_buffer(c);
    }

    // Add byte to buffer
    *(c->rxBuf.tail) = byte;
    c->rxBuf.tail++;

    return is_comm_parse_timeout(c, timeMs);
}

protocol_type_t is_comm_parse_timeout(is_comm_instance_t* c, uint32_t timeMs)
{
    is_comm_buffer_t *buf = &(c->rxBuf);

    #if PKT_PARSER_TIMEOUT_MS
        if (c->processPkt)
        {   // Parse in progress
            if (timeMs > c->parser.timeMs + PKT_PARSER_TIMEOUT_MS)
            {   // Parser timeout.  Increment head and reset parser.
                c->rxBuf.head++;
                is_comm_reset_parser(c);
            }
        }
    #endif

    // Search for packet
    while (buf->scan < buf->tail)
    {
        if (c->processPkt == NULL)
        {   // Scan for packet start
            switch (*(buf->scan))
            {
                case PSC_ISB_PREAMBLE_BYTE1:    if (c->cb.protocolMask & ENABLE_PROTOCOL_ISB)                           { setParserStart(c, processIsbPkt); }       break;
                case PSC_NMEA_START_BYTE:       if (c->cb.protocolMask & (ENABLE_PROTOCOL_NMEA|ENABLE_PROTOCOL_SEPT))   { setParserStart(c, processPreAsciiPkt); }  break;
                case UBLOX_START_BYTE1:         if (c->cb.protocolMask & ENABLE_PROTOCOL_UBLOX)                         { setParserStart(c, processUbloxPkt); }     break;
                case RTCM3_START_BYTE:          if (c->cb.protocolMask & ENABLE_PROTOCOL_RTCM3)                         { setParserStart(c, processRtcm3Pkt); }     break;
                case SPARTN_START_BYTE:         if (c->cb.protocolMask & ENABLE_PROTOCOL_SPARTN)                        { setParserStart(c, processSpartnByte);}    break;
                case SONY_START_BYTE:           if (c->cb.protocolMask & ENABLE_PROTOCOL_SONY)                          { setParserStart(c, processSonyByte); }     break;
                case NOVATEL_SYNC_BYTE1:        if (c->cb.protocolMask & ENABLE_PROTOCOL_NOVATEL)                       { setParserStart(c, processNovatelPkt); }   break;
                default:
                    if (reportParseError(c, EPARSE_STREAM_UNPARSABLE))
                    {
                        return _PTYPE_PARSE_ERROR;
                    }
                    break;
            }
        }
        else
        {   // Parsing packet
            protocol_type_t ptype = c->processPkt(c);
            if (ptype != _PTYPE_NONE)
            {   // Packet found or packet error
                buf->scan++;
                return ptype;
            }
        }

        buf->scan++;
    }

#if PKT_PARSER_TIMEOUT_MS
    if (c->processPkt)
    {   // Parsing in progress.  Record current time.
        c->parser.timeMs = timeMs;
    }
#endif

    return _PTYPE_NONE;
}

static inline void parse_messages(is_comm_instance_t* comm, port_handle_t port)
{
    if (!comm)
        return;

    // Search comm buffer for valid packets
    protocol_type_t ptype;

#if DEBUG_PARSE_MSG
    static const char* ptype_names[_PTYPE_SIZE] = { "NONE", "ERROR", "ISB_ACK", "ISB_CMD", "ISB_DATA", "NMEA", "UBLOX", "RTCM3", "SPARTN", "SONY", "SEPT_SBF", "SEPT_REPLY", "NOVATEL" };
    static char log_msg[512];
    int log_msg_pos = sprintf(log_msg, "parse_messages() parsed:");
#endif

    while ((ptype = is_comm_parse(comm)) != _PTYPE_NONE)
    {
        // Found valid packet
        switch (ptype)
        {
            case _PTYPE_INERTIAL_SENSE_DATA:
                if (comm->cb.isbData)
                {
                    p_data_t data;
                    is_comm_to_isb_p_data(comm, &data);
#if DEBUG_PARSE_MSG
                    log_msg_pos += sprintf(log_msg + log_msg_pos, " [ISB.%03d]", data.hdr.id);
#endif
                    comm->cb.isbData(comm->cb.context, &data, port);
                }
#if DEBUG_PARSE_MSG
                else { log_msg_pos += sprintf(log_msg + log_msg_pos, " [ISB]"); }
#endif
                break;
            case _PTYPE_INERTIAL_SENSE_ACK:
            case _PTYPE_INERTIAL_SENSE_CMD:
                break;
            default:
#if DEBUG_PARSE_MSG
                log_msg_pos += sprintf(log_msg + log_msg_pos, " [%s]", ptype_names[ptype]);
#endif
                if (comm->cb.generic[ptype]) {
                    comm->cb.generic[ptype](comm->cb.context, comm->rxPkt.data.ptr + comm->rxPkt.offset, comm->rxPkt.data.size, port);
                }
                break;
        }

        if (comm->cb.all)
        {
            comm->cb.all(comm->cb.context, ptype, &(comm->rxPkt), port);
        }
    }

#if DEBUG_PARSE_MSG
    log_more_debug(IS_LOG_ISCOMM, "%s", log_msg);
#endif
}

void is_comm_buffer_parse_messages(uint8_t *buf, uint32_t buf_size, is_comm_instance_t* comm)
{
    // Read data into comm buffer.  is_comm_free() modifies comm->rxBuf pointers, call it before using comm->rxBuf.tail.
    int n = (int)_MIN((int)buf_size, is_comm_free(comm));

    memcpy(comm->rxBuf.tail, buf, n);

    // Update comm buffer tail pointer
    comm->rxBuf.tail += n;

    // Parse messages and call corresponding callback functions
    parse_messages(comm, NULL);
}

void is_comm_port_parse_messages(port_handle_t port)
{
    if ((port == NULL) || !(portType(port) & PORT_TYPE__COMM) || !portIsOpened(port))
        return;

    if (COMM_PORT(port)->flags & COMM_PORT_FLAG__EXPLICIT_READ)
        return;

    is_comm_instance_t* comm = &COMM_PORT(port)->comm;

    // Read data into comm buffer.  is_comm_free() modifies comm->rxBuf pointers, call it before using comm->rxBuf.tail.
    int bytesFree = is_comm_free(comm);

    int n = portRead(port, comm->rxBuf.tail, bytesFree);

    if (n <= 0)
    {   // No update
        return;
    }

    // Update comm buffer tail pointer
    comm->rxBuf.tail += n;

    // Parse messages and call corresponding callback functions
    parse_messages(comm, port);
}

int is_comm_get_data_to_buf(uint8_t *buf, uint32_t buf_size, is_comm_instance_t* comm, uint32_t did, uint32_t size, uint32_t offset, uint32_t periodMultiple)
{
    p_data_get_t get;

    get.id = did;
    get.offset = offset;
    get.size = size;
    get.period = periodMultiple;
    get.flags = 0;

    return is_comm_write_to_buf(buf, buf_size, comm, PKT_TYPE_GET_DATA, 0, sizeof(p_data_get_t), 0, &get);
}

int is_comm_get_data(port_handle_t port, uint32_t did, uint32_t size, uint32_t offset, uint32_t periodMultiple)
{
    p_data_get_t get;

    get.id = did;
    get.offset = offset;
    get.size = size;
    get.period = periodMultiple;
    get.flags = 0;

    return is_comm_write(port, PKT_TYPE_GET_DATA, 0, sizeof(p_data_get_t), 0, &get);
}

/**
 * Encode a GET_DATA packet that carries a list of data requests into a caller-provided buffer.
 *
 * The payload is the requests back to back.  A list of one is the same packet as a single request,
 * so it is understood by every receiver; a longer list is recognized by its payload length (see
 * is_comm_get_data_count()).  A receiver that predates request lists acts on the first request only.
 *
 * @param buf      destination buffer for the encoded packet
 * @param buf_size capacity of buf in bytes
 * @param comm     ISComm instance that provides the Tx packet counter
 * @param gets     the requests, each with flags set explicitly
 * @param count    number of requests, 1 to GET_DATA_MAX_REQUESTS
 *
 * @return number of bytes written, or -1 if count is out of range or the packet does not fit in buf
 */
int is_comm_get_data_list_to_buf(uint8_t *buf, uint32_t buf_size, is_comm_instance_t* comm, const p_data_get_t* gets, uint32_t count)
{
    if (gets == NULL || count == 0 || count > GET_DATA_MAX_REQUESTS)
    {
        return -1;
    }

    return is_comm_write_to_buf(buf, buf_size, comm, PKT_TYPE_GET_DATA, 0, count * sizeof(p_data_get_t), 0, gets);
}

/**
 * Encode a GET_DATA packet that carries a list of data requests and write it to a port.
 *
 * See is_comm_get_data_list_to_buf() for the packet layout and how receivers interpret it.
 *
 * @param port  port to write the request to
 * @param gets  the requests, each with flags set explicitly
 * @param count number of requests, 1 to GET_DATA_MAX_REQUESTS
 *
 * @return number of bytes written, or -1 if count is out of range or the write fails
 */
int is_comm_get_data_list(port_handle_t port, const p_data_get_t* gets, uint32_t count)
{
    if (gets == NULL || count == 0 || count > GET_DATA_MAX_REQUESTS)
    {
        return -1;
    }

    return is_comm_write(port, PKT_TYPE_GET_DATA, 0, count * sizeof(p_data_get_t), 0, gets);
}

/**
 * Return the number of data requests in the payload of a received GET_DATA packet.
 *
 * A single request is either the full p_data_get_t or the 8-byte layout without p_data_get_t::flags,
 * which senders that predate the field use.  A longer payload is a list of whole p_data_get_t elements,
 * so its length must be a multiple of sizeof(p_data_get_t).  The two forms cannot be confused because
 * senders of the shorter layout only ever send a single request.  Every other length, including a
 * payload shorter than one request, is malformed; a count of 0 makes the parser reject the packet
 * before it reads any request field.
 *
 * @param payloadSize size of the packet's data in bytes (packet_t::data.size)
 *
 * @return number of requests, or 0 if the payload length is not one of the layouts above
 */
uint32_t is_comm_get_data_count(uint32_t payloadSize)
{
    if (payloadSize == sizeof(p_data_get_t) - sizeof(uint16_t) || payloadSize == sizeof(p_data_get_t))
    {
        return 1;
    }
    if (payloadSize == 0 || payloadSize % sizeof(p_data_get_t))
    {
        return 0;
    }
    return payloadSize / sizeof(p_data_get_t);
}

bool isbStream_shouldPreserve(uint64_t currentBits, uint64_t didBitMask, uint32_t currentPeriodMultiple, int requestedPeriod, bool preserveIfStreaming)
{
    return requestedPeriod == 0
        && preserveIfStreaming
        && (currentBits & didBitMask) != 0
        && currentPeriodMultiple != 0;
}

void is_comm_encode_hdr(packet_t *pkt, uint8_t flags, uint16_t did, uint16_t data_size, uint16_t offset, const void* data)
{
    // Header
    pkt->hdr.preamble = PSC_ISB_PREAMBLE;
    pkt->hdr.flags = flags;
    pkt->hdr.id = (uint8_t)did;
    pkt->hdr.payloadSize = data_size;

    // Payload
    pkt->offset = offset;
    if (offset)
    {   // Offset in payload
        pkt->hdr.flags |= ISB_FLAGS_PAYLOAD_W_OFFSET;
        pkt->hdr.payloadSize += 2;
    }
    pkt->data.ptr = (uint8_t *)data; // discard 'const'
    pkt->data.size = data_size;
    pkt->size = pkt->hdr.payloadSize + sizeof(packet_hdr_t) + 2;    // Pkt header + payload + checksum

    // Header checksum
    pkt->hdrCksum = is_comm_isb_checksum16(0, &pkt->hdr, sizeof(pkt->hdr));
}

#define MEMCPY_INC(dst, src, size)    memcpy((dst), (src), (size)); (dst) += (size);

void memcpyIncUpdateChecksum(uint8_t **dstBuf, const uint8_t* srcBuf, int len, uint16_t *checksum)
{
    *checksum = is_comm_isb_checksum16(*checksum, srcBuf, len);
    MEMCPY_INC(*dstBuf, srcBuf, len);
}

int is_comm_write_isb_precomp_to_buffer(uint8_t *buf, uint32_t buf_size, is_comm_instance_t* comm, packet_t *pkt)
{
    if (pkt->size > buf_size)
    {   // Packet doesn't fit in buffer
        return -1;
    }

    // Set checksum using precomputed header checksum and Write packet to buffer
    pkt->checksum = pkt->hdrCksum;
    MEMCPY_INC(buf, (uint8_t*)&(pkt->hdr), sizeof(packet_hdr_t));                                                   // Header
    if (pkt->offset)
    {
        memcpyIncUpdateChecksum(&buf, (uint8_t*)&(pkt->offset), 2, &(pkt->checksum));                               // Offset (optional)
    }
    if (pkt->data.size)
    {
        memcpyIncUpdateChecksum(&buf, (uint8_t*)pkt->data.ptr, pkt->data.size, &(pkt->checksum));                   // Payload
    }
    MEMCPY_INC(buf, (uint8_t*)&(pkt->checksum), 2);                                                                 // Footer (checksum)

    // Increment Tx count
    comm->txPktCount++;

    return pkt->size;
}

/**
 * Write a precomputed ISB packet to a port after completing its checksum.
 *
 * The packet is assembled in a stack buffer and written with a single port write, so a packet written
 * from another context to the same port cannot be interleaved with it.  The size check uses
 * packet_t::size, which includes the offset field only when the packet has one, so a packet of exactly
 * MAX_MSG_SIZE_ISB bytes is written.
 *
 * @param port port to write to; it must be an open ISComm port
 * @param pkt  packet encoded by is_comm_encode_hdr(), which sets its header, data and size
 *
 * @return number of bytes written, or -1 if the port is not an open ISComm port or the packet is larger
 *         than MAX_MSG_SIZE_ISB
 */
int is_comm_write_isb_precomp_to_port(port_handle_t port, packet_t *pkt)
{
    if ((port == NULL) || !(portType(port) & PORT_TYPE__COMM) || !portIsOpened(port))
    {   // can't write if we don't have a valid port, or the port isn't an ISComm
        return -1;
    }

    if (pkt->size > MAX_MSG_SIZE_ISB)
    {   // Header + optional offset + payload + footer is too large
        return -1;
    }

    // Set checksum using precomputed header checksum
    pkt->checksum = pkt->hdrCksum;

    // Write packet to port in a single write call.  Reentrant function that prevents severed packets written to the port if this function gets interrupted and data written the same port.
    uint8_t buf[MAX_MSG_SIZE_ISB];
    uint8_t *ptr = buf;

    // Set checksum using precomputed header checksum and Write packet to buffer
    MEMCPY_INC(ptr, (uint8_t*)&(pkt->hdr), sizeof(packet_hdr_t));                                                   // Header
    if (pkt->offset)
    {
        memcpyIncUpdateChecksum(&ptr, (uint8_t*)&(pkt->offset), 2, &(pkt->checksum));                               // Offset (optional)
    }
    if (pkt->data.size && pkt->data.ptr)
    {
        memcpyIncUpdateChecksum(&ptr, (uint8_t*)pkt->data.ptr, pkt->data.size, &(pkt->checksum));                   // Payload
    }
    MEMCPY_INC(ptr, (uint8_t*)&(pkt->checksum), 2);                                                                 // Footer (checksum)

    // Write entire packet to port (all at once).
    int n = portWrite(port, buf, (unsigned int)(ptr - buf));

    // Increment Tx count
    COMM_PORT(port)->comm.txPktCount++;

    // Check that number of bytes sent matches packet size.  Return number of bytes written on success or -1 on failure.
    return (n == pkt->size) ? n : -1;
}

int is_comm_write_to_buf(uint8_t* buf, uint32_t buf_size, is_comm_instance_t* comm, uint8_t flags, uint16_t did, uint16_t data_size, uint16_t offset, const void* data)
{
    packet_t txPkt;

    // Encode header and header checksum
    is_comm_encode_hdr(&txPkt, flags, did, data_size, offset, data);

    // Update checksum and write packet to buffer.  Returns number of bytes written on success or -1 on failure.
    return is_comm_write_isb_precomp_to_buffer(buf, buf_size, comm, &txPkt);
}

int is_comm_write(port_handle_t port, uint8_t flags, uint16_t did, uint16_t data_size, uint16_t offset, const void* data)
{
    packet_t txPkt;

    // Encode header and header checksum.  Update checksum and write packet to buffer.  Returns number of bytes written on success or -1 on failure.
    return is_comm_write_pkt(port, &txPkt, flags, did, data_size, offset, data);
}

int is_comm_write_pkt(port_handle_t port, packet_t *txPkt, uint8_t flags, uint16_t did, uint16_t data_size, uint16_t offset, const void* data)
{
    if ((port == NULL) || !(portType(port) & PORT_TYPE__COMM) || !portIsOpened(port))
    {
        return -1;
    }

    // Encode header and header checksum
    is_comm_encode_hdr(txPkt, flags, did, data_size, offset, data);

    // Update checksum and write packet to port.  Returns number of bytes written on success or -1 on failure.
    return is_comm_write_isb_precomp_to_port(port, txPkt);
}

char copyStructPToDataP(p_data_t *data, const void *sptr, const unsigned int maxsize)
{
    if ((unsigned int)(data->hdr.size + data->hdr.offset) <= maxsize)
    {
        memcpy((uint8_t*)(data->ptr), (uint8_t*)sptr + data->hdr.offset, data->hdr.size);
        return 0;
    }
    else
    {
        return -1;
    }
}

char copyDataPToStructP(void *sptr, const p_data_t *data, const unsigned int maxsize)
{
    if ((unsigned int)(data->hdr.size + data->hdr.offset) <= maxsize)
    {
        memcpy((uint8_t*)sptr + data->hdr.offset, data->ptr, data->hdr.size);
        return 0;
    }
    else
    {
        return -1;
    }
}

char copyDataBufPToStructP(void *sptr, const p_data_buf_t *data, const unsigned int maxsize)
{
    if ((unsigned int)(data->hdr.size + data->hdr.offset) <= maxsize)
    {
        memcpy((uint8_t*)sptr + data->hdr.offset, data->buf, data->hdr.size);
        return 0;
    }
    else
    {
        return -1;
    }
}

char copyDataPToDataP(p_data_t *dst, const p_data_t *src, const unsigned int maxsize)
{
    if (src->hdr.size <= maxsize)
    {
        dst->hdr = src->hdr;
        memcpy(dst->ptr, src->ptr, src->hdr.size);
        return 0;
    }
    else
    {
        return -1;
    }
}

/** Copies packet data into a data structure.  Returns 0 on success, -1 on failure. */
char copyDataPToStructP2(void *sptr, const p_data_hdr_t *dataHdr, const uint8_t *dataBuf, const unsigned int maxsize)
{
    if ((unsigned int)(dataHdr->size + dataHdr->offset) <= maxsize)
    {
        memcpy((uint8_t*)sptr + dataHdr->offset, dataBuf, dataHdr->size);
        return 0;
    }
    else
    {
        return -1;
    }
}

/** Copies packet data into a data structure.  Returns 0 on success, -1 on failure. */
char is_comm_copy_to_struct(void *sptr, const is_comm_instance_t *c, const unsigned int maxsize)
{
    const bufPtr_t *data = &(c->rxPkt.data);
    if ((data->size + c->rxPkt.offset) <= maxsize)
    {
        memcpy((uint8_t*)sptr + c->rxPkt.offset, data->ptr, data->size);
        return 0;
    }
    else
    {
        return -1;
    }
}
