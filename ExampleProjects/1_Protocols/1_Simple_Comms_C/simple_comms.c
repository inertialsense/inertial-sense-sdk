/**
 * @file simple_comms.c
 * @brief Minimal pure C example of receiving and decoding Inertial Sense binary (ISB) data with the SDK's ISComm parser.
 *
 * This is the smallest example of the SDK's protocol layer. It is plain C99: no C++, no heap allocation and no SDK
 * code beyond ISComm.c and data_sets.c, so the same calls port directly to a constrained target that has no modern C++
 * compiler. All byte I/O is isolated in the readBytes() and writeBytes() functions below; porting to another target
 * means replacing those two.
 *
 * The example reads bytes from a source, feeds each byte to the ISComm parser with is_comm_parse_byte(), and prints
 * the DID_DEV_INFO and DID_INS_1 messages it decodes. The source is a file of previously recorded device bytes (replay,
 * on every platform), or on POSIX systems a serial port or a tcp://host:port connection to a live device. For a live
 * source it first asks the device for those messages with is_comm_get_data_to_buf(). The received bytes can be
 * recorded to a file with -r and replayed later.
 *
 * @author Hephaestus on 2026-12-17
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#endif

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if !defined(_WIN32)
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>
#endif

#include "ISComm.h"

#define DEFAULT_BAUD_RATE   921600u            //!< serial baud rate used when -b is not given
#define DEFAULT_TIMEOUT_S   10u                //!< seconds a live source is read for when -t is not given
#define INS_PERIOD_MULTIPLE 100u               //!< DID_INS_1 broadcast period, as a multiple of the device's base period
#define READ_CHUNK_SIZE     512u               //!< bytes requested from the source per read
#define READ_POLL_MS        200                //!< how long one read of a live source waits for data, in milliseconds
#define TX_BUF_SIZE         64u                //!< size of the buffer a request packet is encoded into
#define HOST_BUF_SIZE       256u               //!< size of the buffer a tcp:// host name is copied into
#define RAD_TO_DEG          57.29577951308232  //!< radians to degrees

#define READ_EOF            0     //!< readBytes() result: the source ended
#define READ_ERROR          (-1)  //!< readBytes() result: the read failed
#define READ_TIMEOUT        (-2)  //!< readBytes() result: no data arrived before the poll interval elapsed

/** A source of bytes: a file for replay, or on POSIX a file descriptor for a serial port or TCP socket. */
typedef struct {
    FILE* file;  //!< replay file, or NULL when fd is used
    int fd;      //!< serial port or socket descriptor, or -1 when file is used
} ByteSource;

/** The command line options. */
typedef struct {
    const char* source;       //!< file path, "-" for stdin, serial device path, or tcp://host:port
    const char* recordPath;   //!< file the received bytes are written to, or NULL
    unsigned baudRate;        //!< serial baud rate
    unsigned timeoutSeconds;  //!< how long a live source is read for
    unsigned maxInsCount;     //!< stop after this many DID_INS_1 messages; 0 means no limit
} Options;

/** Counters reported when the example finishes. */
typedef struct {
    unsigned isbPackets;  //!< valid ISB data packets decoded
    unsigned insCount;    //!< DID_INS_1 messages printed
} Stats;

#if !defined(_WIN32)

/**
 * Converts a baud rate to the termios speed constant.
 * @param baudRate the baud rate, one of 115200, 230400, 460800 or 921600
 * @param speed receives the termios constant
 * @return 0 on success, -1 if the baud rate is not supported
 */
static int baudToSpeed(unsigned baudRate, speed_t* speed) {
    switch (baudRate) {
        case 115200:
            *speed = B115200;
            return 0;
        case 230400:
            *speed = B230400;
            return 0;
        case 460800:
            *speed = B460800;
            return 0;
        case 921600:
            *speed = B921600;
            return 0;
        default:
            return -1;
    }
}

/**
 * Opens a serial port for raw 8N1 reads and writes.
 * @param path the serial device path, for example /dev/ttyACM0
 * @param baudRate the baud rate
 * @return the file descriptor, or -1 on failure
 */
static int openSerial(const char* path, unsigned baudRate) {
    speed_t speed;
    struct termios tio;
    int fd;

    if (baudToSpeed(baudRate, &speed) != 0) {
        fprintf(stderr, "Unsupported baud rate %u\n", baudRate);
        return -1;
    }
    fd = open(path, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        fprintf(stderr, "Cannot open %s: %s\n", path, strerror(errno));
        return -1;
    }
    if (tcgetattr(fd, &tio) != 0) {
        fprintf(stderr, "%s is not a serial port\n", path);
        close(fd);
        return -1;
    }
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_lflag = 0;
    tio.c_cflag = CS8 | CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        fprintf(stderr, "Cannot configure %s: %s\n", path, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

/**
 * Connects to a TCP server.
 * @param spec the address in the form tcp://host:port
 * @return the socket descriptor, or -1 on failure
 */
static int openTcp(const char* spec) {
    char host[HOST_BUF_SIZE];
    const char* address = spec + strlen("tcp://");
    const char* colon = strrchr(address, ':');
    struct addrinfo hints;
    struct addrinfo* result = NULL;
    struct addrinfo* entry;
    int fd = -1;

    if (colon == NULL || colon == address || (size_t)(colon - address) >= sizeof(host)) {
        fprintf(stderr, "Expected tcp://host:port, got %s\n", spec);
        return -1;
    }
    memcpy(host, address, (size_t)(colon - address));
    host[colon - address] = '\0';

    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, colon + 1, &hints, &result) != 0) {
        fprintf(stderr, "Cannot resolve %s\n", spec);
        return -1;
    }
    for (entry = result; entry != NULL; entry = entry->ai_next) {
        fd = socket(entry->ai_family, entry->ai_socktype, entry->ai_protocol);
        if (fd < 0) {
            continue;
        }
        if (connect(fd, entry->ai_addr, entry->ai_addrlen) == 0) {
            break;
        }
        close(fd);
        fd = -1;
    }
    freeaddrinfo(result);
    if (fd < 0) {
        fprintf(stderr, "Cannot connect to %s\n", spec);
    }
    return fd;
}

#endif  // !defined(_WIN32)

/**
 * Opens the byte source named on the command line.
 * A name starting with tcp:// is a TCP connection, a name that is a serial device is opened as one, and anything else
 * is a file of recorded bytes ("-" is standard input). Serial and TCP sources are POSIX only.
 * @param options the parsed command line options
 * @param source receives the opened source
 * @return 1 if the source is live (a request must be sent to it), 0 if it is a replay file, -1 on failure
 */
static int openSource(const Options* options, ByteSource* source) {
    source->file = NULL;
    source->fd = -1;

    if (strcmp(options->source, "-") == 0) {
        source->file = stdin;
        return 0;
    }
#if !defined(_WIN32)
    if (strncmp(options->source, "tcp://", 6) == 0) {
        source->fd = openTcp(options->source);
        return source->fd < 0 ? -1 : 1;
    }
    if (strncmp(options->source, "/dev/", 5) == 0) {
        source->fd = openSerial(options->source, options->baudRate);
        return source->fd < 0 ? -1 : 1;
    }
#endif
    source->file = fopen(options->source, "rb");
    if (source->file == NULL) {
        fprintf(stderr, "Cannot open %s\n", options->source);
        return -1;
    }
    return 0;
}

/**
 * Closes a source opened by openSource().
 * @param source the source to close
 */
static void closeSource(ByteSource* source) {
    if (source->file != NULL && source->file != stdin) {
        fclose(source->file);
    }
#if !defined(_WIN32)
    if (source->fd >= 0) {
        close(source->fd);
    }
#endif
}

/**
 * Reads bytes from the source. This is one of the two functions to replace when porting to another target.
 * @param source the source to read from
 * @param buf receives the bytes
 * @param size the capacity of buf in bytes
 * @return the number of bytes read, READ_EOF if the source ended, READ_TIMEOUT if a live source had no data within
 *   READ_POLL_MS, or READ_ERROR on failure
 */
static int readBytes(ByteSource* source, uint8_t* buf, size_t size) {
    if (source->file != NULL) {
        size_t count = fread(buf, 1, size, source->file);
        return count > 0 ? (int)count : READ_EOF;
    }
#if !defined(_WIN32)
    {
        struct pollfd pfd;
        ssize_t count;

        pfd.fd = source->fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        if (poll(&pfd, 1, READ_POLL_MS) < 0) {
            return errno == EINTR ? READ_TIMEOUT : READ_ERROR;
        }
        if ((pfd.revents & POLLIN) == 0) {
            return (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) ? READ_ERROR : READ_TIMEOUT;
        }
        count = read(source->fd, buf, size);
        if (count < 0) {
            return READ_ERROR;
        }
        return count > 0 ? (int)count : READ_EOF;
    }
#else
    return READ_ERROR;
#endif
}

/**
 * Writes bytes to a live source. This is one of the two functions to replace when porting to another target.
 * @param source the source to write to
 * @param buf the bytes to send
 * @param size the number of bytes in buf
 * @return 0 if all bytes were written, -1 on failure
 */
static int writeBytes(ByteSource* source, const uint8_t* buf, size_t size) {
#if !defined(_WIN32)
    while (size > 0) {
        ssize_t count = write(source->fd, buf, size);
        if (count < 0) {
            if (errno == EINTR) {
                continue;
            }
            return -1;
        }
        buf += count;
        size -= (size_t)count;
    }
    return 0;
#else
    (void)source;
    (void)buf;
    (void)size;
    return -1;
#endif
}

/**
 * Asks a live device to send DID_DEV_INFO once and DID_INS_1 periodically.
 * is_comm_get_data_to_buf() encodes a request into a plain buffer, so no SDK port object is needed.
 * @param source the live source to send the requests to
 * @param comm the parser instance, which supplies the transmit packet counter
 * @return 0 on success, -1 on failure
 */
static int sendRequests(ByteSource* source, is_comm_instance_t* comm) {
    uint8_t tx[TX_BUF_SIZE];
    int size = is_comm_get_data_to_buf(tx, sizeof(tx), comm, DID_DEV_INFO, 0, 0, 0);

    if (size <= 0 || writeBytes(source, tx, (size_t)size) != 0) {
        return -1;
    }
    size = is_comm_get_data_to_buf(tx, sizeof(tx), comm, DID_INS_1, 0, 0, INS_PERIOD_MULTIPLE);
    if (size <= 0 || writeBytes(source, tx, (size_t)size) != 0) {
        return -1;
    }
    return 0;
}

/**
 * Prints the message held in the parser if it is DID_DEV_INFO or DID_INS_1.
 * is_comm_copy_to_struct() copies the received bytes to their offset in a local structure of the DID's type.
 * @param comm the parser instance holding a just-parsed ISB packet
 * @param stats the counters to update
 */
static void handleIsbPacket(const is_comm_instance_t* comm, Stats* stats) {
    p_data_t data;

    stats->isbPackets++;
    is_comm_to_isb_p_data(comm, &data);

    if (data.hdr.id == DID_DEV_INFO) {
        dev_info_t info;
        memset(&info, 0, sizeof(info));
        if (is_comm_copy_to_struct(&info, comm, sizeof(info)) == 0) {
            printf("DEV_INFO serial=%u hardware=%u.%u.%u firmware=%u.%u.%u.%u\n", (unsigned)info.serialNumber, (unsigned)info.hardwareVer[0], (unsigned)info.hardwareVer[1],
                   (unsigned)info.hardwareVer[2], (unsigned)info.firmwareVer[0], (unsigned)info.firmwareVer[1], (unsigned)info.firmwareVer[2], (unsigned)info.firmwareVer[3]);
        }
    } else if (data.hdr.id == DID_INS_1) {
        ins_1_t ins;
        memset(&ins, 0, sizeof(ins));
        if (is_comm_copy_to_struct(&ins, comm, sizeof(ins)) == 0) {
            stats->insCount++;
            printf("INS_1 tow=%.3f lla=%.7f,%.7f,%.2f rpy_deg=%.2f,%.2f,%.2f\n", ins.timeOfWeek, ins.lla[0], ins.lla[1], ins.lla[2], ins.theta[0] * RAD_TO_DEG, ins.theta[1] * RAD_TO_DEG,
                   ins.theta[2] * RAD_TO_DEG);
        }
    }
}

/**
 * Parses the command line.
 * @param argc the argument count
 * @param argv the arguments
 * @param options receives the options
 * @return 0 on success, -1 if the arguments are invalid
 */
static int parseArguments(int argc, char** argv, Options* options) {
    int i;

    options->source = NULL;
    options->recordPath = NULL;
    options->baudRate = DEFAULT_BAUD_RATE;
    options->timeoutSeconds = DEFAULT_TIMEOUT_S;
    options->maxInsCount = 0;

    for (i = 1; i < argc; i++) {
        if (argv[i][0] == '-' && argv[i][1] != '\0') {
            if (i + 1 >= argc) {
                return -1;
            }
            switch (argv[i][1]) {
                case 'n':
                    options->maxInsCount = (unsigned)strtoul(argv[++i], NULL, 10);
                    break;
                case 't':
                    options->timeoutSeconds = (unsigned)strtoul(argv[++i], NULL, 10);
                    break;
                case 'b':
                    options->baudRate = (unsigned)strtoul(argv[++i], NULL, 10);
                    break;
                case 'r':
                    options->recordPath = argv[++i];
                    break;
                default:
                    return -1;
            }
        } else if (options->source == NULL) {
            options->source = argv[i];
        } else {
            return -1;
        }
    }
    return options->source == NULL ? -1 : 0;
}

/**
 * Prints the command line usage.
 * @param exeName the program name
 */
static void printUsage(const char* exeName) {
    printf("Usage: %s <source> [-n <ins count>] [-t <seconds>] [-b <baud>] [-r <record file>]\n", exeName);
    printf("  <source>  recorded bytes file (\"-\" for stdin), serial device such as /dev/ttyACM0, or tcp://host:port\n");
    printf("  -n        stop after this many DID_INS_1 messages (default: no limit)\n");
    printf("  -t        seconds to read from a live source (default %u)\n", DEFAULT_TIMEOUT_S);
    printf("  -b        serial baud rate (default %u)\n", DEFAULT_BAUD_RATE);
    printf("  -r        also write the received bytes to this file, for later replay\n");
}

/**
 * Runs the example: opens the source, requests data from a live device, then parses until the source ends, the INS
 * count is reached or the timeout elapses.
 * @param argc the argument count
 * @param argv the arguments
 * @return 0 on success, 1 on bad arguments or I/O failure
 */
int main(int argc, char** argv) {
    Options options;
    ByteSource source;
    is_comm_instance_t comm;
    uint8_t commBuf[MAX_MSG_SIZE];
    uint8_t rxBuf[READ_CHUNK_SIZE];
    Stats stats = {0, 0};
    FILE* record = NULL;
    time_t startTime;
    int live;
    int status = 0;

    if (parseArguments(argc, argv, &options) != 0) {
        printUsage(argv[0]);
        return 1;
    }
    live = openSource(&options, &source);
    if (live < 0) {
        return 1;
    }
    if (options.recordPath != NULL) {
        record = fopen(options.recordPath, "wb");
        if (record == NULL) {
            fprintf(stderr, "Cannot open %s for writing\n", options.recordPath);
            closeSource(&source);
            return 1;
        }
    }

    /* STEP 1: initialize the parser with a receive buffer, and enable only the ISB protocol. */
    is_comm_init(&comm, commBuf, sizeof(commBuf), NULL);
    is_comm_set_protocol_mask(&comm, ENABLE_PROTOCOL_ISB);

    /* STEP 2: ask a live device for the data to receive. */
    if (live && sendRequests(&source, &comm) != 0) {
        fprintf(stderr, "Failed to send the data requests\n");
        status = 1;
    }

    /* STEP 3: read bytes and feed each one to the parser; a completed ISB packet is handled as it arrives. */
    startTime = time(NULL);
    while (status == 0 && (options.maxInsCount == 0 || stats.insCount < options.maxInsCount)) {
        int count = readBytes(&source, rxBuf, sizeof(rxBuf));
        int i;

        if (count == READ_EOF) {
            break;
        }
        if (count == READ_ERROR) {
            fprintf(stderr, "Read failed\n");
            status = 1;
            break;
        }
        if (count == READ_TIMEOUT) {
            if (live && (unsigned)(time(NULL) - startTime) >= options.timeoutSeconds) {
                break;
            }
            continue;
        }
        if (record != NULL) {
            fwrite(rxBuf, 1, (size_t)count, record);
        }
        for (i = 0; i < count; i++) {
            if (is_comm_parse_byte(&comm, rxBuf[i]) == _PTYPE_INERTIAL_SENSE_DATA) {
                handleIsbPacket(&comm, &stats);
            }
        }
        if (live && (unsigned)(time(NULL) - startTime) >= options.timeoutSeconds) {
            break;
        }
    }

    printf("Done: %u ISB packets, %u INS_1 messages, %u parse errors\n", stats.isbPackets, stats.insCount, (unsigned)comm.rxErrorCount);

    if (record != NULL) {
        fclose(record);
    }
    closeSource(&source);
    return status;
}
