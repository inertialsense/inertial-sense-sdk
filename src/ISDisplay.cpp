/*
MIT LICENSE

Copyright (c) 2014-2025 Inertial Sense, Inc. - http://inertialsense.com

Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files(the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions :

The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/

/**
 * @file ISDisplay.cpp
 * @brief Console/terminal display and formatting helper for cltool-style host applications:
 *        renders received device data sets as human-readable text, tracks per-DID receive
 *        statistics, and drives an interactive terminal UI for viewing/editing a data set.
 *
 * @author Jeff Johnson on 2017-02-10
 * @copyright Copyright (c) 2014-2026 Inertial Sense, Inc. All rights reserved.
 */

#include <stdio.h>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <math.h>
#include <string.h>
#include <algorithm>
#include <cstdlib>

#include "DataCSV.h"
#include "ISConstants.h"
#include "ISUtilities.h"
#include "ISDisplay.h"
#include "ISStatusDecode.h"
#include "ISMagCalCoverage.h"
#include "ISPose.h"
#include "ISEarth.h"
#include "ISDevice.h"

#if PLATFORM_IS_WINDOWS

#include <conio.h>

#endif

#if PLATFORM_IS_LINUX || PLATFORM_IS_APPLE

#include <unistd.h>
#include <sys/time.h>
#include <termios.h>

#endif

using namespace std;

#define PRINTV3_P1              "%8.1f,%8.1f,%8.1f"
#define PRINTV3_P2              " %8.2f,%8.2f,%8.2f"
#define PRINTV3_P3              "  %8.3f,%8.3f,%8.3f"
#define PRINTV4_P1              "%8.1f,%8.1f,%8.1f,%8.1f"
#define PRINTV4_P2              " %8.2f,%8.2f,%8.2f,%8.2f"
#define PRINTV4_P3              "  %8.3f,%8.3f,%8.3f,%8.3f"
#define PRINTV3_LLA             "%13.7f,%13.7f,%7.1f ellipsoid"
#define PRINTV3_LLA_MSL         "%13.7f,%13.7f,%7.1f MSL"
#define BUF_SIZE 8192

#define DATASET_VIEW_NUM_ROWS   25
#define DISPLAY_DELTA_TIME      0    // show delta time instead of time
#define SNPRINTF_ID_NAME(id)    SNPRINTF(ptr, ptrEnd - ptr, "(%d) %s:", id, cISDataMappings::DataName(id))

static bool s_exitProgram;

#if PLATFORM_IS_WINDOWS

// Forward declaration for cleanup function
static void restoreCursorOnExit();

static bool ctrlHandler(DWORD fdwCtrlType)
{
    switch (fdwCtrlType)
    {
    case CTRL_C_EVENT:
    case CTRL_CLOSE_EVENT:
    case CTRL_BREAK_EVENT:
    case CTRL_LOGOFF_EVENT:
    case CTRL_SHUTDOWN_EVENT:
    {
        // Restore cursor before exit using both Windows API and ANSI codes
        HANDLE hOut = GetStdHandle(STD_OUTPUT_HANDLE);
        if (hOut != INVALID_HANDLE_VALUE)
        {
            CONSOLE_CURSOR_INFO cursorInfo;
            if (GetConsoleCursorInfo(hOut, &cursorInfo))
            {
                cursorInfo.bVisible = TRUE;
                SetConsoleCursorInfo(hOut, &cursorInfo);
            }
        }
        // Also send ANSI escape code as fallback
        fputs("\x1b[?25h", stdout);
        fflush(stdout);
        fflush(stderr);
        
        s_exitProgram = true;
        return true;
    }
    default:
        return false;
    }
}

static void restoreCursorOnExit()
{
    // Use both Windows API and ANSI escape codes for maximum compatibility
    HANDLE hOut = GetStdHandle(STD_OUTPUT_HANDLE);
    if (hOut != INVALID_HANDLE_VALUE)
    {
        CONSOLE_CURSOR_INFO cursorInfo;
        if (GetConsoleCursorInfo(hOut, &cursorInfo))
        {
            cursorInfo.bVisible = TRUE;
            SetConsoleCursorInfo(hOut, &cursorInfo);
        }
    }
    
    // Also send ANSI escape code to show cursor (as a fallback/supplement)
    fputs("\x1b[?25h", stdout);
    fflush(stdout);
    fflush(stderr);
}

#else

#include <signal.h>

static void signalFunction(int sig)
{
    (void)sig;
    s_exitProgram = true;
}

#endif

/**
 * @brief Constructor for cInertialSenseDisplay.
 * @param displayMode The display mode to use (e.g., DMODE_PRETTY, DMODE_SCROLL).
 */
cInertialSenseDisplay::cInertialSenseDisplay(eDisplayMode displayMode)
{
    m_displayMode = displayMode;

#if PLATFORM_IS_WINDOWS

    // Hide cursor
    ShowCursor(false);

    if (!SetConsoleCtrlHandler((PHANDLER_ROUTINE)ctrlHandler, true))
    {
        std::cout << "Failed to set console ctrl handler!" << endl;
    }

    // Register cleanup function to restore cursor on exit (handles unexpected termination)
    atexit(restoreCursorOnExit);

#else

    signal(SIGINT, signalFunction);

#endif

}

/**
 * @brief Destructor for cInertialSenseDisplay.
 */
cInertialSenseDisplay::~cInertialSenseDisplay()
{

#if PLATFORM_IS_WINDOWS

    // Restore cursor visibility on Windows
    ShowCursor(true);

#else

    if (m_nonblockingkeyboard)
    {   // Revert terminal changes from KeyboardNonBlock();
        ResetTerminalMode();
    }

#endif

}

/**
 * @brief Shows or hides the console cursor.
 * @param visible True to show the cursor, false to hide it.
 */
void cInertialSenseDisplay::ShowCursor(bool visible)
{

#if PLATFORM_IS_WINDOWS

    m_windowsConsoleOut = GetStdHandle(STD_OUTPUT_HANDLE);
    CONSOLE_CURSOR_INFO cursorInfo;
    if (GetConsoleCursorInfo(m_windowsConsoleOut, &cursorInfo))
    {
        cursorInfo.bVisible = visible ? TRUE : FALSE;
        SetConsoleCursorInfo(m_windowsConsoleOut, &cursorInfo);
    }
    
    // Also use ANSI escape codes for extra reliability
    if (visible)
    {
        fputs("\x1b[?25h", stdout);  // Show cursor
    }
    else
    {
        fputs("\x1b[?25l", stdout);  // Hide cursor
    }
    fflush(stdout);

#endif

}

/**
 * @brief Performs shutdown operations, such as showing the cursor.
 */
void cInertialSenseDisplay::ShutDown()
{
    ShowCursor(true);
//     cout << "Shutting down..." << endl;
}

/**
 * @brief Clears the console screen.
 */
void cInertialSenseDisplay::Clear(void)
{
    if (!m_interactiveMode)
    {
        return;
    }

#if PLATFORM_IS_WINDOWS

    COORD topLeft = { 0, 0 };
    HANDLE console = GetStdHandle(STD_OUTPUT_HANDLE);
    CONSOLE_SCREEN_BUFFER_INFO screen;
    DWORD written;
    GetConsoleScreenBufferInfo(console, &screen);
    FillConsoleOutputCharacterA(console, ' ', screen.dwSize.X * screen.dwSize.Y, topLeft, &written);
    FillConsoleOutputAttribute(console, FOREGROUND_GREEN | FOREGROUND_RED | FOREGROUND_BLUE, screen.dwSize.X * screen.dwSize.Y, topLeft, &written);
    SetConsoleCursorPosition(console, topLeft);

#else

    printf("\x1B[2J"); // VT100 terminal command

#endif
}

/**
 * @brief Moves the console cursor to the home position (top-left).
 */
void cInertialSenseDisplay::Home(void)
{
    if (!m_interactiveMode)
    {
        return;
    }

#if PLATFORM_IS_WINDOWS

    COORD topLeft = { 0, 0 };
    SetConsoleCursorPosition(m_windowsConsoleOut, topLeft);

#else

    printf("\x1B[H"); // VT100 terminal command

#endif

}

/**
 * @brief Moves the console cursor to a specific row.
 * @param y The row number.
 */
void cInertialSenseDisplay::GoToRow(int y)
{

#if PLATFORM_IS_WINDOWS

    COORD pos = { 0, (int16_t)y };
    SetConsoleCursorPosition(m_windowsConsoleOut, pos);

#else

    printf("\x1B[%dH", y); // VT100 terminal command

#endif

}

/**
 * @brief Moves the console cursor to a specific column and row.
 * @param x The column number.
 * @param y The row number.
 */
void cInertialSenseDisplay::GoToColumnAndRow(int x, int y)
{

#if PLATFORM_IS_WINDOWS

    COORD pos = { (int16_t)x, (int16_t)y };
    SetConsoleCursorPosition(m_windowsConsoleOut, pos);

#else

    printf("\x1B[%d;%df", y, x); // VT100 terminal command

#endif

}

/**
 * @brief Returns the standard header string for the display.
 * @return The header string.
 */
std::string cInertialSenseDisplay::Header()
{
    return "$ Inertial Sense.  CTRL-C to terminate.  ";
}

/**
 * @brief Returns the welcome message including the header.
 * @return The welcome message string.
 */
std::string cInertialSenseDisplay::Hello()
{
    return Header() + "\n";
}

/**
 * @brief Returns a connected status message with elapsed time and port statistics.
 * @return The connected status string.
 */
std::string cInertialSenseDisplay::Connected()
{
    // Apply this breaking change in Develop and document in change_log.md
    // Uncomment this to prevent printing "Connected" message when outputOnceDid is set.  
    // You also need to remove " << endl" from all instances of "cout << Connected() << endl;"
    // if (!m_outputOnceDid.empty())
    // {   // Don't print connected message if outputOnceDid is set
    //     return "";
    // }

    if (m_startMs==0)
    {   // Initialize start time
        m_startMs = current_timeMs();
    }

    unsigned int timeMs = current_timeMs();

    // cltool elapsed
    unsigned int elapsedMs = timeMs - m_startMs;
    unsigned int totalSeconds = elapsedMs / 1000;
    unsigned int hours = totalSeconds / 3600;
    unsigned int minutes = (totalSeconds % 3600) / 60;
    unsigned int seconds = totalSeconds % 60;

    std::ostringstream stream;
    stream << Header() << "Connected.  ";
    stream << hours << ':'
        << std::setw(2) << std::setfill('0') << minutes << ':'
        << std::setw(2) << std::setfill('0') << seconds << 's';
    if (m_device && m_device->port && ((portType(m_device->port) & PORT_TYPE__COMM) == PORT_TYPE__COMM)) {
        comm_port_t* comPort = COMM_PORT(m_device->port);
        stream << ", Tx " << std::to_string(comPort->comm.txPktCount);
        stream << ", Rx " << std::to_string(comPort->comm.rxPktCount);
        if (comPort->base.stats) {
            stream << " (" << (comPort->base.stats->rxBytesPerSec ? std::to_string(comPort->base.stats->rxBytesPerSec) : "--") << " bytes/s)";
        }
    }
    stream << "     " << std::endl;

    return stream.str();
}

/**
 * @brief Returns a replay status message.
 * @param speed The replay speed multiplier.
 * @return The replay status string.
 */
std::string cInertialSenseDisplay::Replay(double speed)
{
    char buf[BUF_SIZE];

    SNPRINTF(buf, BUF_SIZE, "%sReplay mode at %.1lfx speed.  \n", Header().c_str(), speed);

    return buf;
}

/**
 * @brief Returns a goodbye message.
 * @return The goodbye message string.
 */
std::string cInertialSenseDisplay::Goodbye()
{
    return "\nThanks for using Inertial Sense!\n";
}


/**
 * @brief Sets the keyboard to non-blocking mode.
 */
void cInertialSenseDisplay::SetKeyboardNonBlocking()
{
    m_nonblockingkeyboard = true;

#if !PLATFORM_IS_WINDOWS

    struct termios new_settings;
    tcgetattr(0, &orig_termios_);
    new_settings = orig_termios_;
    new_settings.c_lflag &= ~ICANON;
    new_settings.c_lflag &= ~ECHO;
    // new_settings.c_lflag &= ~ISIG;    // disable ctrl-c signal
    new_settings.c_cc[VMIN] = 0;
    new_settings.c_cc[VTIME] = 0;
    tcsetattr(0, TCSANOW, &new_settings);

#endif

}

/**
 * @brief Resets the terminal mode to its original settings.
 */
void cInertialSenseDisplay::ResetTerminalMode()
{

#if !PLATFORM_IS_WINDOWS

    tcsetattr(0, TCSANOW, &orig_termios_);

#endif

}

/**
 * @brief Checks if a keyboard key has been pressed.
 * @return True if a key has been pressed, false otherwise.
 */
int cInertialSenseDisplay::KeyboardHit()
{

#if PLATFORM_IS_WINDOWS

    return _kbhit();

#else

    struct timeval tv = { 0L, 0L };
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(0, &fds);
    return select(1, &fds, NULL, NULL, &tv);

#endif

}

/**
 * @brief Reads a character from the keyboard.
 * @return The character read.
 */
int cInertialSenseDisplay::GetChar()
{

#if PLATFORM_IS_WINDOWS

    return _getch();

#else

    struct termios oldt, newt;
    tcgetattr(STDIN_FILENO, &oldt);             /* store old settings*/
    newt = oldt;                                /* copy old settings to new settings */
    newt.c_lflag &= ~(ICANON);                  /* change settings */
    tcsetattr(STDIN_FILENO, TCSANOW, &newt);    /* apply the new settings immediatly */
    int ch = getchar();                         /* standard getchar call */
    tcsetattr(STDIN_FILENO, TCSANOW, &oldt);    /* reapply the old settings */
    return ch;

#endif

}

/**
 * @brief Checks if the program should exit.
 * @return True if the program should exit, false otherwise.
 */
bool cInertialSenseDisplay::ExitProgram()
{
    return s_exitProgram;
}

/**
 * @brief Sets the flag to indicate that the program should exit.
 */
void cInertialSenseDisplay::SetExitProgram()
{
    s_exitProgram = true;
}

/**
 * @brief Processes incoming data buffers.
 * @param data Pointer to the data buffer.
 * @param enableReplay True if replay is enabled.
 * @param replaySpeedX Replay speed multiplier.
 */
void cInertialSenseDisplay::ProcessData(p_data_buf_t* data, bool enableReplay, double replaySpeedX)
{
    p_data_t pdata = {};
    pdata.hdr = data->hdr;
    pdata.ptr = data->buf;
    ProcessData(&pdata, enableReplay, replaySpeedX);
}


// Return true on refresh
/**
 * @brief Processes incoming data packets and updates the display.
 * @param data Pointer to the data packet.
 * @param enableReplay True if replay is enabled.
 * @param replaySpeedX Replay speed multiplier.
 */
void cInertialSenseDisplay::ProcessData(p_data_t* data, bool enableReplay, double replaySpeedX)
{
    if (m_displayMode == DMODE_QUIET)
    {
        return;
    }

    unsigned int curTimeMs = current_timeMs();

    m_enableReplay = enableReplay;
    m_replaySpeedX = replaySpeedX;

    if (enableReplay)
    {
        static bool isTowMode = false;
        static unsigned int gpsTowMsOffset = 0;
        static unsigned int msgTimeMsOffset = 0;
        unsigned int msgTimeMs = 0;

        // Copy only new data
        uDatasets d = {};
        copyDataPToStructP(&d, data, sizeof(uDatasets));

        // Record message time.  In either ToW or time since boot.
        switch (data->hdr.id)
        {
            // Time of week - double
        case DID_INS_1:
        case DID_INS_2:
            msgTimeMs = (unsigned int)(1000.0 * d.ins1.timeOfWeek);
            isTowMode = true;
            break;

            // Time of week - uint32 ms
        case DID_SYS_PARAMS:
            msgTimeMs = d.gnssPos.timeOfWeekMs;
            isTowMode = true;
            break;

        case DID_GNSS1_POS:
        case DID_GNSS1_RTK_POS:
            msgTimeMs = d.gnssPos.timeOfWeekMs;
            gpsTowMsOffset = (unsigned int)(1000.0 * d.gnssPos.towOffset);
            isTowMode = true;
            break;

        case DID_GNSS1_RTK_POS_REL:
            msgTimeMs = d.gnssRtkRel.timeOfWeekMs;
            isTowMode = true;
            break;

        case DID_GNSS1_RTK_POS_MISC:
            msgTimeMs = d.gnssPos.timeOfWeekMs;
            gpsTowMsOffset = (unsigned int)(1000.0 * d.gnssPos.towOffset);
            isTowMode = false;
            break;
        
        // Time since boot - double
        case DID_MAGNETOMETER:
        case DID_BAROMETER:
        case DID_SYS_SENSORS:
        case DID_PIMU:
        case DID_IMU:
        case DID_IMUS:
        case DID_INL2_STATES:
        case DID_GNSS_BASE_RAW:
            if (isTowMode)
                msgTimeMs = (unsigned int)(1000.0 * d.imu.time) + gpsTowMsOffset;
            else
                msgTimeMs = (unsigned int)(1000.0 * d.imu.time);
            break;

        case DID_EVENT:

            break;

            // Unidentified data type
//         default: printf("Unknown DID %d\t", data->hdr.id);    return;            
        }


        // Control replay rate
        if (msgTimeMs != 0 && replaySpeedX > 0.0)
        {
            for (;;)
            {
                curTimeMs = current_timeMs();

                // Replay speed
                unsigned int replayTimeMs = (unsigned int)(long)(((double)curTimeMs) * replaySpeedX);

                // Reinitialize message offset
                if ((msgTimeMs + msgTimeMsOffset - replayTimeMs) > 1500)
                    msgTimeMsOffset = replayTimeMs - msgTimeMs;

                // Proceed if we're caught up
                if (replayTimeMs >= msgTimeMs + msgTimeMsOffset)
                    break;

                // Add delay
//                 SLEEP_US(1000);
                // SLEEP_MS(10);
            }
        }
    }


    static unsigned int timeSinceClearMs = 0;
    static char idHist[DID_COUNT] = { 0 };

    if ((m_displayMode != DMODE_SCROLL) && (m_displayMode != DMODE_RAW_PARSE))
    {
        // Clear display every 2 seconds or if we start seeing new messages.
        if (curTimeMs - timeSinceClearMs > 2000 || curTimeMs < timeSinceClearMs || idHist[data->hdr.id] == 0)
        {
            Clear();
            idHist[data->hdr.id] = 1;
            timeSinceClearMs = curTimeMs;
        }
    }

    if (m_editData.did == data->hdr.id)
    {   // Copy data
        copyDataPToDataP(&m_editData.pData, data, ISB_MAX_DATASET_SIZE);
    }

    // Save data to be displayed from PrintData()
    switch (m_displayMode)
    {
    default:
        break;

    case DMODE_PRETTY:
        // Data stays at fixed location (no scroll history)
        DataToVector(data);
        break;

    case DMODE_STATS:
        DataToStats(data);
        break;

    case DMODE_RAW_PARSE:   // fallthrough to DMODE_SCROLL
    case DMODE_SCROLL:      // Scroll display
        std::cout << DataToString(data) << std::endl;
        break;
    }

    // if we are doing a onceDid for any other display type, and we got it, shutdown normally, ASAP, but not immediately...
    if (std::find(m_outputOnceDid.begin(), m_outputOnceDid.end(), data->hdr.id) != m_outputOnceDid.end())
    {
        SetExitProgram();
    }
}

// Print data to standard out at the following refresh rate.  Return true to refresh display.
/**
 * @brief Prints data to standard output at a controlled refresh rate.
 * @param refreshPeriodMs The minimum time in milliseconds between refreshes.
 * @return True if the display was refreshed, false otherwise.
 */
bool cInertialSenseDisplay::PrintData(unsigned int refreshPeriodMs)
{
    unsigned int curTimeMs = current_timeMs();
    static unsigned int timeSinceRefreshMs = curTimeMs;

    // Limit display refresh rate
    if ((curTimeMs - timeSinceRefreshMs) < refreshPeriodMs)
    {
        if (!s_exitProgram) // if we are about to exit, allow this as a final Display update.
            return false;
    }
    timeSinceRefreshMs = curTimeMs;

    // Display Data
    switch (m_displayMode)
    {
    default:	// Do not display
        break;

    case DMODE_PRETTY:
        Home();
        if (m_enableReplay)
            std::cout << Replay(m_replaySpeedX) << std::endl;
        else
            std::cout << Connected() << std::endl;

        std::cout << TakePendingBells() << VectorToString();
        return true;

    case DMODE_EDIT:
        Home();
        if (m_enableReplay)
            std::cout << Replay(m_replaySpeedX) << std::endl;
        else
            std::cout << Connected() << std::endl;

        // Generic column format
        std::cout << DatasetToString(&m_editData.pData);
        return true;

    case DMODE_STATS:
        Home();
            std::cout << Connected() << std::endl;
        PrintStats();
        return true;

    case DMODE_SCROLL:    // Scroll display 
        break;
    }

    return false;
}

/**
 * @brief Prints the IS_COMM status, including packet counts and parse errors.
 * @param comm Pointer to the is_comm_instance_t structure.
 * @return A string containing the formatted IS_COMM status.
 */
std::string cInertialSenseDisplay::PrintIsCommStatus(is_comm_instance_t *comm)
{
    if (comm == NULL)
        return "";

    std::stringstream ss;
    ss << "is_comm stats:  Rx " << std::setw (10) << comm->rxPktCount;

    if (comm->rxErrorCount)
    {
#define HLINE_DIVIDER "============================================================================"
        ss << std::endl;
        ss << HLINE_DIVIDER << std::endl;
        ss << comm->rxErrorCount << " PARSE ERRORS!!!" << std::endl;
        std::string name;
        for (int i=0; i<NUM_EPARSE_ERRORS; i++)
        {
            switch(i)
            {
            case EPARSE_INVALID_PREAMBLE:       name = "INVALID_PREAMBLE";               break;
            case EPARSE_INVALID_SIZE:           name = "INVALID_SIZE";                   break;
            case EPARSE_INVALID_CHKSUM:         name = "INVALID_CHKSUM";                 break;
            case EPARSE_INVALID_DATATYPE:       name = "INVALID_DATATYPE";               break;
            case EPARSE_MISSING_EOS_MARKER:     name = "MISSING_EOS_MARKER";             break;
            case EPARSE_INCOMPLETE_PACKET:      name = "INCOMPLETE_PACKET";              break;
            case EPARSE_INVALID_HEADER:         name = "INVALID_HEADER";                 break;
            case EPARSE_INVALID_PAYLOAD:        name = "INVALID_PAYLOAD";                break;
            case EPARSE_RXBUFFER_FLUSHED:       name = "RXBUFFER_FLUSHED";               break;
            case EPARSE_STREAM_UNPARSABLE:      name = "STREAM_UNPARSABLE";              break;
            default:                            name = "EPARSE " + std::to_string(i);    break;
            }
            ss << std::setw(5) << std::right << comm->rxErrorTypeCount[i] << " " << std::setw(20) << std::setfill(' ') << std::left << name << std::right;
            if ((i+1)%3 == 0)
            {   // print three columns
                ss << std::endl;
            }
        }
        ss << std::endl;
        ss << HLINE_DIVIDER << std::endl;
    }
    else
    {
        ss << "   No parse errors.";
    }
    ss << std::endl;

    return ss.str();
}

/**
 * @brief Converts the stored vector of DID messages to a single string for display.
 * @return A concatenated string of all DID messages.
 */
std::string cInertialSenseDisplay::VectorToString()
{
    std::stringstream ss;

    for (size_t i = 0; i < m_didMsgs.size(); i++)
    {
        if (m_didMsgs[i].size())
        {
            ss << m_didMsgs[i];
        }
    }

    return ss.str();
}

/**
 * @brief Stores a formatted data string in an internal vector for later display.
 * @param data Pointer to the data packet.
 */
void cInertialSenseDisplay::DataToVector(const p_data_t* data)
{
    size_t id = data->hdr.id;
    if (m_didMsgs.size() <= id)
    {   // Resize vector if necessary
        m_didMsgs.resize(id + 1);
    }
    // Add string to vector
    m_didMsgs[id] = DataToString(data);
}

/**
 * @brief Updates statistics for a given data ID.
 * @param data Pointer to the data packet.
 */
void cInertialSenseDisplay::DataToStats(const p_data_t* data)
{
    size_t id = data->hdr.id;
    if (m_didStats.size() <= id)
    {   // Resize vector if necessary
        m_didStats.resize(id + 1);
    }

    // Update stats
    int curTimeMs = current_timeMs();
    sDidStats& s = m_didStats[id];
    s.count++;
    if (s.lastTimeMs)
        s.rxDtMs = curTimeMs - s.lastTimeMs;
    s.lastTimeMs = curTimeMs;

    double ts = cISDataMappings::Timestamp(&data->hdr, data->ptr);
    if (ts != 0.0)
    {
        if (s.lastTs != 0.0)
        {
            s.tsDtMs = (ts - s.lastTs) * 1.0e3;
            s.hasTsDtMs = true;
        }
        s.lastTs = ts;
    }
}

/**
 * @brief Prints collected data statistics to the console.
 */
void cInertialSenseDisplay::PrintStats()
{
    // Display stats
    printf("    Count   rxDtMs   tsDtMs  DID  Name \n");
    for (int i = 0; i < (int)m_didStats.size(); i++)
    {
        sDidStats& s = m_didStats[i];
        if (s.count)
        {
            if (s.hasTsDtMs)
                printf("%9d %8d %8.3f %4d  %s\n", s.count, s.rxDtMs, s.tsDtMs, i, cISDataMappings::DataName(i));
            else
                printf("%9d %8d %8s %4d  %s\n", s.count, s.rxDtMs, "", i, cISDataMappings::DataName(i));
        }
    }
}

/**
 * @brief Converts a data packet to a formatted string based on its DID.
 * @param data Pointer to the data packet.
 * @return A formatted string representation of the data.
 */
std::string cInertialSenseDisplay::DataToString(const p_data_t* data)
{
    if (data->hdr.id == 0 || data->hdr.size == 0 || data->ptr == 0)
    {
        return "";
    }

    uDatasets d = {};

    // Copy only new data
    copyDataPToStructP(&d, data, sizeof(uDatasets));

    if (m_displayMode == DMODE_RAW_PARSE)
    {
        return DataToStringPacket((const char *) data->ptr, data->hdr, 32, true);
    }

    std::string str;
    switch (data->hdr.id)
    {
        case DID_EVB_DEV_INFO:      // FALL THROUGH
        case DID_GPX_DEV_INFO:      // FALL THROUGH
        case DID_DEV_INFO:          str = DataToStringDevInfo(d.devInfo, data->hdr);            break;
        case DID_IMUS_RAW:          // FALL THROUGH
        case DID_IMUS:              str = DataToStringIMUs(d.imus, data->hdr);                  break;
        case DID_IMU:               str = DataToStringIMU(d.imu, data->hdr);                    break;
        case DID_PIMU:              str = DataToStringPreintegratedImu(d.pImu, data->hdr);      break;
        case DID_INS_1:             str = DataToStringINS1(d.ins1, data->hdr);                  break;
        case DID_INS_2:             str = DataToStringINS2(d.ins2, data->hdr);                  break;
        case DID_INS_3:             str = DataToStringINS3(d.ins3, data->hdr);                  break;
        case DID_INS_4:             str = DataToStringINS4(d.ins4, data->hdr);                  break;
        case DID_BAROMETER:         str = DataToStringBarometer(d.baro, data->hdr);             break;
        case DID_MAGNETOMETER:      str = DataToStringMagnetometer(d.mag, data->hdr);           break;
        case DID_MAG_CAL:           str = DataToStringMagCal(d.magCal, data->hdr);              break;
        case DID_MAG_CAL_COVERAGE:  str = DataToStringMagCalCoverage(d.magCalCoverage, data->hdr);  break;
        case DID_GNSS1_VERSION:      // FALL THROUGH
        case DID_GNSS2_VERSION:      str = DataToStringGnssVersion(d.gnssVer, data->hdr);       break;
        case DID_GNSS1_STATUS:  // FALL THROUGH
        case DID_GNSS2_STATUS:
            str = DataToStringGnssStatus(d.gnssStatus, data->hdr);
            break;
        case DID_GNSS1_POS:          // FALL THROUGH
        case DID_GNSS2_POS:          // FALL THROUGH
        case DID_GNSS1_RTK_POS:      str = DataToStringGnssPos(d.gnssPos, data->hdr);           break;
        case DID_GNSS1_RTK_POS_REL:  str = DataToStringRtkRel(d.gnssRtkRel, data->hdr);         break;
        case DID_GNSS1_RTK_POS_MISC: str = DataToStringRtkMisc(d.gnssRtkMisc, data->hdr);       break;
        case DID_GNSS2_RTK_CMP_REL:  str = DataToStringRtkRel(d.gnssRtkRel, data->hdr);         break;
        case DID_GNSS2_RTK_CMP_MISC: str = DataToStringRtkMisc(d.gnssRtkMisc, data->hdr);       break;
        case DID_GNSS1_RAW:          // FALL THROUGH
        case DID_GNSS2_RAW:          // FALL THROUGH
        case DID_GNSS_BASE_RAW:      str = DataToStringRawGNSS(d.gnssRaw, data->hdr);           break;
        case DID_GNSS1_SAT:
        case DID_GNSS2_SAT:          str = DataToStringGnssSat(d.gnssSat, data->hdr);           break;
        // case DID_GNSS1_SIG:
        // case DID_GNSS2_SIG:          str = DataToStringGnssSig(d.gnssSig, data->hdr);          break;
        case DID_SURVEY_IN:         str = DataToStringSurveyIn(d.surveyIn, data->hdr);          break;
        case DID_SYS_PARAMS:        str = DataToStringSysParams(d.sysParams, data->hdr);        break;
        case DID_SYS_SENSORS:       str = DataToStringSysSensors(d.sysSensors, data->hdr);      break;
        case DID_RTOS_INFO:         str = DataToStringRTOS(d.rtosInfo, data->hdr);              break;
        case DID_SENSORS_ADC:       str = DataToStringSensorsADC(d.sensorsAdc, data->hdr);      break;
        case DID_WHEEL_ENCODER:     str = DataToStringWheelEncoder(d.wheelEncoder, data->hdr);  break;
        case DID_GPX_RTOS_INFO:     str = DataToStringGRTOS(d.gRtosInfo, data->hdr);            break;
        case DID_GPX_STATUS:        str = DataToStringGPXStatus(d.gpxStatus, data->hdr);        break;
        case DID_DEBUG_ARRAY:       str = DataToStringDebugArray(d.imxDebugArray, data->hdr);   break;
        case DID_GPX_DEBUG_ARRAY:   str = DataToStringDebugArray(d.gpxDebugArray, data->hdr);   break;
        case DID_PORT_MONITOR:      str = DataToStringPortMonitor(d.portMonitor, data->hdr);    break;
        case DID_GPX_PORT_MONITOR:  str = DataToStringPortMonitor(d.portMonitor, data->hdr);    break;
        case DID_EVENT:             str = DataToStringEvent(d.event, data->hdr);                break;
        default:
            if (m_showRawHex)
                str = DataToStringRawHex((const char *)data->ptr, data->hdr, 32);
            else if (m_editData.did == data->hdr.id)
            {   // Default view
                str = DatasetToString(&m_editData.pData);
            }
            else
            {
                std::ostringstream oss;
                oss << "(" << std::setw(3) << std::to_string(data->hdr.id) << ") " << std::string(cISDataMappings::DataName(data->hdr.id)) << std::endl;
                str = oss.str();
            }
            break;
    }

    return str;
}

char* cInertialSenseDisplay::StatusToString(char* ptr, char* ptrEnd, const uint32_t insStatus, const uint32_t hdwStatus)
{
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tSTATUS\n");
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t\tSatellite Rx %d     Aiding: Mag %d, GNSS (Hdg %d, Pos %d)\n",
        (hdwStatus & HDW_STATUS_GNSS_SATELLITE_RX_VALID) != 0,
        (insStatus & INS_STATUS_MAG_AIDING_HEADING) != 0,
        (insStatus & INS_STATUS_GNSS_AIDING_HEADING) != 0,
        (insStatus & INS_STATUS_GNSS_AIDING_POS) != 0);
    if (insStatus & INS_STATUS_NAV_MODE)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t\tMode: NAV ");
    }
    else
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t\tMode: AHRS");
    }
    switch (INS_STATUS_SOLUTION(insStatus))
    {
        default:
        case INS_STATUS_SOLUTION_OFF:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: OFF\n");                 break;
        case INS_STATUS_SOLUTION_ALIGNING:              ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: ALIGNING\n");            break;
        case INS_STATUS_SOLUTION_NAV:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: NAV\n");                 break;
        case INS_STATUS_SOLUTION_NAV_HIGH_VARIANCE:     ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: NAV HIGH VARIANCE\n");   break;
        case INS_STATUS_SOLUTION_AHRS:                  ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: AHRS\n");                break;
        case INS_STATUS_SOLUTION_AHRS_HIGH_VARIANCE:    ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: AHRS HIGH VARIANCE\n");  break;
        case INS_STATUS_SOLUTION_VRS:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: VRS\n");                 break;
        case INS_STATUS_SOLUTION_VRS_HIGH_VARIANCE:     ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Solution: VRS HIGH VARIANCE\n");   break;
    }
//     ptr += SNPRINTF(ptr, ptrEnd - ptr, "         Align Good: Att %d, Vel %d, Pos %d\n",
//         (insStatus & INS_STATUS_ATT_ALIGN_GOOD) != 0,
//         (insStatus & INS_STATUS_VEL_ALIGN_GOOD) != 0,
//         (insStatus & INS_STATUS_POS_ALIGN_GOOD) != 0);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t\tErrors    Rx parse %d, temperature %d, self-test %d\n",
        HDW_STATUS_COM_PARSE_ERROR_COUNT(hdwStatus),
        (hdwStatus & HDW_STATUS_ERR_TEMPERATURE) != 0,
        (hdwStatus & HDW_STATUS_BIT_MASK) == HDW_STATUS_BIT_FAILED);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t\thdwStatus (0x%08X)", hdwStatus);
    std::string statusStr;
    if (hdwStatus & HDW_STATUS_SYSTEM_RESET_REQUIRED) {
        statusStr = statusStr + (statusStr.length() > 0 ? " | " : "") + "RESET REQUIRED";
    }
    if (hdwStatus & HDW_STATUS_ERR_COM_TX_LIMITED) {
        statusStr = statusStr + (statusStr.length() > 0 ? " | " : "") + "TX LIMITED";
    }
    if (hdwStatus & HDW_STATUS_ERR_COM_RX_OVERRUN) {
        statusStr = statusStr + (statusStr.length() > 0 ? " | " : "") + "RX OVERRUN";
    }

    if (statusStr.length() > 0) {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " :: *** %s ***", statusStr.c_str());
    }
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");

    return ptr;
}

char* cInertialSenseDisplay::InsStatusToSolStatusString(char* ptr, char* ptrEnd, const uint32_t insStatus)
{
    switch (INS_STATUS_SOLUTION(insStatus))
    {
    default:
    case INS_STATUS_SOLUTION_OFF:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, ", OFF      ");    break;
    case INS_STATUS_SOLUTION_ALIGNING:              ptr += SNPRINTF(ptr, ptrEnd - ptr, ", ALIGNING ");    break;
    case INS_STATUS_SOLUTION_NAV:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, ", NAV      ");    break;
    case INS_STATUS_SOLUTION_NAV_HIGH_VARIANCE:     ptr += SNPRINTF(ptr, ptrEnd - ptr, ", NAV VARIA");    break;
    case INS_STATUS_SOLUTION_AHRS:                  ptr += SNPRINTF(ptr, ptrEnd - ptr, ", AHRS     ");    break;
    case INS_STATUS_SOLUTION_AHRS_HIGH_VARIANCE:    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", AHRS VARI");    break;
    case INS_STATUS_SOLUTION_VRS:                   ptr += SNPRINTF(ptr, ptrEnd - ptr, ", VRS      ");    break;
    case INS_STATUS_SOLUTION_VRS_HIGH_VARIANCE:     ptr += SNPRINTF(ptr, ptrEnd - ptr, ", VRS VARI ");    break;
    }

    return ptr;
}

std::string cInertialSenseDisplay::DataToStringINS1(const ins_1_t &ins1, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(ins1.timeOfWeek - lastTime);
    lastTime = ins1.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", ins1.timeOfWeek);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr = InsStatusToSolStatusString(ptr, ptrEnd, ins1.insStatus);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " theta[%6.2f,%6.2f,%7.2f], uvw[%6.2f,%6.2f,%6.2f], lla[%12.7f,%12.7f,%7.1f], ned[%6.3f,%6.3f,%6.3f]",
            ins1.theta[0] * C_RAD2DEG_F,
            ins1.theta[1] * C_RAD2DEG_F,
            ins1.theta[2] * C_RAD2DEG_F,
            ins1.uvw[0], ins1.uvw[1], ins1.uvw[2],
            ins1.lla[0], ins1.lla[1], ins1.lla[2],
            ins1.ned[0], ins1.ned[1], ins1.ned[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tEuler\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P2 "\n",
            ins1.theta[0] * C_RAD2DEG_F,    // Roll
            ins1.theta[1] * C_RAD2DEG_F,    // Pitch
            ins1.theta[2] * C_RAD2DEG_F);    // Yaw
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tUVW\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
            ins1.uvw[0],                    // U body velocity
            ins1.uvw[1],                    // V body velocity
            ins1.uvw[2]);                    // W body velocity
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tLLA\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_LLA "\n",
            ins1.lla[0],                    // INS Latitude
            ins1.lla[1],                    // INS Longitude
            ins1.lla[2]);                    // INS Ellipsoid altitude (meters)
        ptr = StatusToString(ptr, ptrEnd, ins1.insStatus, ins1.hdwStatus);
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringINS2(const ins_2_t &ins2, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(ins2.timeOfWeek - lastTime);
    lastTime = ins2.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", ins2.timeOfWeek);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr = InsStatusToSolStatusString(ptr, ptrEnd, ins2.insStatus);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " qn2b[%6.3f,%6.3f,%6.3f,%6.3f], uvw[%6.2f,%6.2f,%6.2f], lla[%12.7f,%12.7f,%7.1f]",
            ins2.qn2b[0], ins2.qn2b[1], ins2.qn2b[2], ins2.qn2b[3],
            ins2.uvw[0], ins2.uvw[1], ins2.uvw[2],
            ins2.lla[0], ins2.lla[1], ins2.lla[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tQn2b\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV4_P3 "\n", // Quaternion attitude rotation
            ins2.qn2b[0],                                   // W
            ins2.qn2b[1],                                   // X
            ins2.qn2b[2],                                   // Y
            ins2.qn2b[3]);                                  // Z
        float theta[3];
        quat2euler(ins2.qn2b, theta);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t(Euler)\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P2 "\n", // Convert quaternion to euler rotation
            theta[0] * C_RAD2DEG_F,                         // Roll
            theta[1] * C_RAD2DEG_F,                         // Pitch
            theta[2] * C_RAD2DEG_F);                        // Yaw
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tUVW\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
            ins2.uvw[0],                                    // U body velocity
            ins2.uvw[1],                                    // V body velocity
            ins2.uvw[2]);                                   // W body velocity
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tLLA\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_LLA "\n",
            ins2.lla[0],                                    // INS Latitude
            ins2.lla[1],                                    // INS Longitude
            ins2.lla[2]);                                   // INS Ellipsoid altitude (meters)
        ptr = StatusToString(ptr, ptrEnd, ins2.hdwStatus, ins2.hdwStatus);
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringINS3(const ins_3_t &ins3, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(ins3.timeOfWeek - lastTime);
    lastTime = ins3.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", ins3.timeOfWeek);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr = InsStatusToSolStatusString(ptr, ptrEnd, ins3.insStatus);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " qn2b[%6.3f,%6.3f,%6.3f,%6.3f], uvw[%6.2f,%6.2f,%6.2f], lla[%12.7f,%12.7f,%7.1f]",
            ins3.qn2b[0], ins3.qn2b[1], ins3.qn2b[2], ins3.qn2b[3],
            ins3.uvw[0], ins3.uvw[1], ins3.uvw[2],
            ins3.lla[0], ins3.lla[1], ins3.lla[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tQn2b\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV4_P3 "\n", // Quaternion attitude rotation
            ins3.qn2b[0],                                   // W
            ins3.qn2b[1],                                   // X
            ins3.qn2b[2],                                   // Y
            ins3.qn2b[3]);                                  // Z
        float theta[3];
        quat2euler(ins3.qn2b, theta);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t(Euler)\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P2 "\n", // Convert quaternion to euler rotation
            theta[0] * C_RAD2DEG_F,                         // Roll
            theta[1] * C_RAD2DEG_F,                         // Pitch
            theta[2] * C_RAD2DEG_F);                        // Yaw
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tUVW\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
            ins3.uvw[0],                                    // U body velocity
            ins3.uvw[1],                                    // V body velocity
            ins3.uvw[2]);                                   // W body velocity
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tLLA\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_LLA_MSL "\n",
            ins3.lla[0],                                    // INS Latitude
            ins3.lla[1],                                    // INS Longitude
            ins3.lla[2]);                                   // INS Ellipsoid altitude (meters)
        ptr = StatusToString(ptr, ptrEnd, ins3.insStatus, ins3.hdwStatus);
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringINS4(const ins_4_t &ins4, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(ins4.timeOfWeek - lastTime);
    lastTime = ins4.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", ins4.timeOfWeek);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr = InsStatusToSolStatusString(ptr, ptrEnd, ins4.insStatus);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " qe2b[%6.3f,%6.3f,%6.3f,%6.3f], ve[%6.2f,%6.2f,%6.2f], ecef[%12.7f,%12.7f,%7.1f]",
            ins4.qe2b[0], ins4.qe2b[1], ins4.qe2b[2], ins4.qe2b[3],
            ins4.ve[0], ins4.ve[1], ins4.ve[2],
            ins4.ecef[0], ins4.ecef[1], ins4.ecef[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tQe2b\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV4_P3 "\n", // Quaternion attitude rotation
            ins4.qe2b[0],                                   // W
            ins4.qe2b[1],                                   // X
            ins4.qe2b[2],                                   // Y
            ins4.qe2b[3]);                                  // Z
        float theta[3];
        qe2b2EulerNedEcef(theta, (float*)ins4.qe2b, (double*)ins4.ecef);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t(Euler)\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P2 "\n", // Convert quaternion to euler rotation
            theta[0] * C_RAD2DEG_F,                         // Roll
            theta[1] * C_RAD2DEG_F,                         // Pitch
            theta[2] * C_RAD2DEG_F);                        // Yaw
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tVE\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P3 "\n",
            ins4.ve[0],                                     // X ECEF velocity
            ins4.ve[1],                                     // Y ECEF velocity
            ins4.ve[2]);                                    // Z ECEF velocity
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tECEF\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P3 "\n",
            ins4.ecef[0],                                   // X ECEF position
            ins4.ecef[1],                                   // Y ECEF position
            ins4.ecef[2]);                                  // Z ECEF position
        ptr = StatusToString(ptr, ptrEnd, ins4.insStatus, ins4.hdwStatus);
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringIMUs(const imus_t &imus, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

    int numDevices = (int)IMUS_T_NUM_DEVICES(hdr.size);
    return std::string(buf) + DataToStringIMUs(imus, numDevices, m_displayMode != DMODE_SCROLL);
}

std::string cInertialSenseDisplay::DataToStringIMU(const imu_t &imu, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

    return std::string(buf) + DataToStringIMU(imu, m_displayMode != DMODE_SCROLL);
}

std::string cInertialSenseDisplay::DataToStringIMU(const imu_t &imu, bool full)
{
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(imu.time - lastTime);
    lastTime = imu.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", imu.time);
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", status: 0x%08X", imu.status);

    if (!full)
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", pqr[%5.1f,%5.1f,%5.1f]",
            imu.I.pqr[0] * C_RAD2DEG_F,
            imu.I.pqr[1] * C_RAD2DEG_F,
            imu.I.pqr[2] * C_RAD2DEG_F);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", acc[%5.1f,%5.1f,%5.1f]",
            imu.I.acc[0], imu.I.acc[1], imu.I.acc[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tPQR\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
            imu.I.pqr[0] * C_RAD2DEG_F,     // P angular rate
            imu.I.pqr[1] * C_RAD2DEG_F,     // Q angular rate
            imu.I.pqr[2] * C_RAD2DEG_F);    // R angular rate
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tAcc\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
            imu.I.acc[0],                   // X acceleration
            imu.I.acc[1],                   // Y acceleration
            imu.I.acc[2]);                  // Z acceleration
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringIMUs(const imus_t &imus, int numDevices, bool full)
{
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(imus.time - lastTime);
    lastTime = imus.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", imus.time);
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", status: 0x%08X", imus.status);

    if (full)
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");

    for (int i = 0; i < numDevices; i++)
    {
        imu_t imu = {};
        imu.time = imus.time;
        imu.status = imus.status;
        imu.I = imus.I[i];

        if (!full)
        {   // Single line format
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "  IMU%d:", i);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, " pqr[%5.1f,%5.1f,%5.1f]",
                imu.I.pqr[0] * C_RAD2DEG_F,
                imu.I.pqr[1] * C_RAD2DEG_F,
                imu.I.pqr[2] * C_RAD2DEG_F);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, ", acc[%5.1f,%5.1f,%5.1f]",
                imu.I.acc[0], imu.I.acc[1], imu.I.acc[2]);
        }
        else
        {   // Spacious format
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tIMU%d\n", i);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tPQR\t");
            ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
                imu.I.pqr[0] * C_RAD2DEG_F,
                imu.I.pqr[1] * C_RAD2DEG_F,
                imu.I.pqr[2] * C_RAD2DEG_F);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tAcc\t");
            ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P1 "\n",
                imu.I.acc[0], imu.I.acc[1], imu.I.acc[2]);
        }
    }

    return buf;
}
 

std::string cInertialSenseDisplay::DataToStringPreintegratedImu(const pimu_t &imu, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(imu.time - lastTime);
    lastTime = imu.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs, dt:%6.3f", imu.time, imu.dt);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", theta[%6.3f,%6.3f,%6.3f], vel[%6.3f,%6.3f,%6.3f]",
            imu.theta[0] * C_RAD2DEG_F,
            imu.theta[1] * C_RAD2DEG_F,
            imu.theta[2] * C_RAD2DEG_F,
            imu.vel[0], imu.vel[1], imu.vel[2]);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\ttheta\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P3 "\n",
            imu.theta[0] * C_RAD2DEG_F,     // P angular rate
            imu.theta[1] * C_RAD2DEG_F,     // Q angular rate
            imu.theta[2] * C_RAD2DEG_F);    // R angular rate
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tvel\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P3 "\n",
            imu.vel[0],                     // X acceleration
            imu.vel[1],                     // Y acceleration
            imu.vel[2]);                    // Z acceleration
    }    return buf;
}

std::string cInertialSenseDisplay::DataToStringBarometer(const barometer_t &baro, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(baro.time - lastTime);
    lastTime = baro.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", baro.time);
#endif

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %.2fkPa", baro.bar);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %.1fm", baro.mslBar);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %.2fC", baro.barTemp);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", Humid. %.1f%%", baro.humidity);

    if (m_displayMode == DMODE_PRETTY)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringMagnetometer(const magnetometer_t &mag, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(mag.time - lastTime[i]);
    lastTime[i] = mag.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", mag.time);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", mag[%6.2f,%6.2f,%6.2f]",
            mag.mag[0],                     // X magnetometer
            mag.mag[1],                     // Y magnetometer
            mag.mag[2]);                    // Z magnetometer
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tmag\t");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P2 "\n",
            mag.mag[0],                     // X magnetometer
            mag.mag[1],                     // Y magnetometer
            mag.mag[2]);                    // Z magnetometer
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringMagCal(const mag_cal_t &mag, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

    switch (mag.state)
    {
    default:                            ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d,               ", mag.state);   break;
    case MAG_CAL_STATE_MULTI_AXIS:      ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (MULTI-AXIS), ", mag.state);    break;
    case MAG_CAL_STATE_SINGLE_AXIS:     ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (SINGLE-AXIS), ", mag.state);   break;
    case MAG_CAL_STATE_MULTI_AXIS_CLASSIC: ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (MULTI-AXIS CLASSIC), ", mag.state); break;
    case MAG_CAL_STATE_ABORT:           ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (ABORT    ), ", mag.state);     break;
    case MAG_CAL_STATE_RECAL_RUNNING:   ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (Recal-ing), ", mag.state);     break;
    case MAG_CAL_STATE_RECAL_COMPLETE:  ptr += SNPRINTF(ptr, ptrEnd - ptr, "  state %3d (Recal done), ", mag.state);    break;
    }

    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "   progress: %3.0f %%,   declination: %4.1f",
            mag.progress,
            mag.declination * C_RAD2DEG_F);
    }

    if (m_displayMode == DMODE_PRETTY)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

/** Single glyph for a coverage cell: '.' empty, ':' thin, 'o' covered, 'O' well covered, '#' saturated, '-' empty but not required. */
static char magCalCellGlyph(const mag_cal_coverage_t &cover, unsigned cell)
{
    unsigned n = magCalCellGet(&cover, cell);
    if (n == 0)                             return magCalCellRequired(&cover, cell) ? '.' : '-';
    if (n < MAG_CAL_COVERAGE_MIN_COUNT)     return ':';
    if (n < 6)                              return 'o';
    if (n < MAG_CAL_CELL_SATURATED)         return 'O';
    return '#';
}

std::string cInertialSenseDisplay::DataToStringMagCalCoverage(const mag_cal_coverage_t &coverIn, const p_data_hdr_t& hdr)
{
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    // Terminal bell: the instruction changed (move to the next face) or the calibration completed. Pretty mode redraws the screen from cached text, so its bells are
    // kept out of the text and rung once by the redraw (TakePendingBells()); elsewhere the text is printed once and carries them (BEL is non-printing).
    const int bells = magCalChimeCount(m_lastMagCalCov, m_lastMagCalCoverValid, coverIn);
    if (m_displayMode == DMODE_PRETTY) m_pendingBells += bells;
    else for (int i = bells; i > 0 && ptr < ptrEnd - 1; i--) *ptr++ = '\a';
    m_lastMagCalCov = coverIn; m_lastMagCalCoverValid = true;
    mag_cal_coverage_t cover = coverIn;
    if (!(cover.flags & MAG_CAL_FLAG_REQUIRED_VALID)) magCalRequireAll(&cover);      // the wire contract: an unknown required mask means every cell is required
    ptr += SNPRINTF_ID_NAME(hdr.id);

    static const char *lifecycle[] = { "NOT CALIBRATED", "COLLECTING", "FITTING", "COMPLETE", "ABORTED", "NOT SUPPORTED", "CALIBRATED" };
    static const char *quality[]   = { "none", "poor", "degraded", "good" };
    const char *qualityStr = cover.quality < 4 ? quality[cover.quality] : "unknown";

    // Fixed three-line layout (status, detail, instruction). Every line is kept under 80 columns so none can wrap: a wrapped line
    // changes the line count and makes an in-place redraw jump.
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %s%s  progress %u%%",
        cover.lifecycle < 7 ? lifecycle[cover.lifecycle] : "?",
        cover.mode == MAG_CAL_STATE_MULTI_AXIS ? " multi-axis" : (cover.mode == MAG_CAL_STATE_SINGLE_AXIS ? " single-axis" : ""),
        cover.progressPct);
    static const char *fitStageName[] = { "", "few samples", "r2<=0", "no +eigenvalue", "bad eigenvector", "not ellipsoid", "not pos-def", "sphere failed", "norm tolerance", "1-axis fit" };
    char detail[96];
    SNPRINTF(detail, sizeof(detail), "map %u%%  quality %s%s  Tcal %.1f  samples %u%s%s", cover.coveragePct, qualityStr, (cover.flags & MAG_CAL_FLAG_QUALITY_HELD) ? " (held: turning fast)" : "", cover.fitQuality, cover.sampleCount,
        (cover.fitStage && cover.fitStage < 10 && cover.lifecycle == MAG_CAL_LC_FITTING) ? "  fit: " : "", (cover.fitStage && cover.fitStage < 10 && cover.lifecycle == MAG_CAL_LC_FITTING) ? fitStageName[cover.fitStage] : "");

    // Instruction text: shared with EvalTool so every front end says the same thing. Pretty mode gives it two lines of 74 columns, filled part by part ("; " separated),
    // so the guidance after a long reason is never cut off.
    char instr[160] = "";
    magCalInstruction(&cover, instr, sizeof(instr));
    const bool haveGuide = magCalHaveGuide(&cover) != 0;
    std::string instrLine[2];
    {
        std::string rest = instr; int line = 0;
        while (!rest.empty() && line < 2)
        {
            const size_t sep = rest.find("; ");
            const std::string part = rest.substr(0, sep);
            rest = (sep == std::string::npos) ? std::string() : rest.substr(sep + 2);
            if (!instrLine[line].empty() && instrLine[line].size() + 2 + part.size() > 74) line++;
            if (line > 1) break;
            instrLine[line] += (instrLine[line].empty() ? "" : "; ") + part;
        }
    }

    // The ring the turn sweeps (cells marked '*' that it will fill): the circle round the floor direction (while turning) or round the pose face (while aiming)
    bool ringOn = false; uint8_t ringMask[MAG_CAL_RING_MASK_BYTES] = { 0 };
    float sinI = 0.0f;
    if (haveGuide && magCalSinI(&cover, &sinI))
    {
        const bool turning = cover.guidePhase == MAG_CAL_PHASE_TURN && (cover.flags & MAG_CAL_FLAG_GRAVITY_VALID);
        const int8_t *ax8 = turning ? cover.gravDir : cover.poseDir;
        float ax[3] = { ax8[0] / 127.0f, ax8[1] / 127.0f, ax8[2] / 127.0f };
        magCalRingMask(ax, sinI, ringMask); ringOn = true;
    }
    unsigned nowCell = 0xFFFF;      // where the field is pointing now (sensor frame), if known
    if (cover.fieldDir[0] || cover.fieldDir[1] || cover.fieldDir[2])
    {   float f[3] = { cover.fieldDir[0] / 127.0f, cover.fieldDir[1] / 127.0f, cover.fieldDir[2] / 127.0f }; unsigned c; if (magCalCellIndexOfVector(f, &c)) nowCell = c; }

    if (m_displayMode == DMODE_PRETTY)
    {   // Map: rows = latitude band (top = +Z in the sensor frame), columns = longitude sector (atan2(y,x), -180 to +180 deg)
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n  %-78.78s\n", detail);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "  > %-74.74s\n", instrLine[0].c_str());
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "    %-74.74s\n", instrLine[1].c_str());
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "  . missing  : thin  o ok  O good  # full  - n/a  @ now  * this turn fills\n");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "  lon:      -180             0            +180\n");
        for (int z = MAG_CAL_CELL_Z_BANDS - 1; z >= 0; z--)
        {
            float zc = ((z + 0.5f) * (2.0f / MAG_CAL_CELL_Z_BANDS)) - 1.0f;
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "   z %+5.2f  ", zc);
            for (int l = 0; l < MAG_CAL_CELL_LON_SECTORS && ptr < ptrEnd - 4; l++)
            {
                unsigned cell = (unsigned)(z * MAG_CAL_CELL_LON_SECTORS + l);
                bool fills = ringOn && magCalRingHas(ringMask, cell) && magCalCellRequired(&cover, cell) && magCalCellGet(&cover, cell) < MAG_CAL_COVERAGE_MIN_COUNT;
                *ptr++ = (cell == nowCell) ? '@' : (fills ? '*' : magCalCellGlyph(cover, cell));      // where the field is now always shows
                *ptr++ = ' ';
            }
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
        }
    }
    else
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "  %s", detail);
        if (instr[0]) ptr += SNPRINTF(ptr, ptrEnd - ptr, "  [%s]", instr);
        if (m_displayMode != DMODE_SCROLL) ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }
    *ptr = 0;
    return buf;
}

/**
 * Formats gnss_status_t (DID_GNSS1_STATUS, DID_GNSS2_STATUS) for the console.
 *
 * The phase, the antenna state and the flags that are set are named by the status decode table, and the init step by the
 * GnssStep table. In scrolling mode the message is one line. Otherwise it is several: the receiver and its counters, the
 * flags, the satellite summary, and one line for each constellation that has tracked satellites, giving the satellites and
 * the mean carrier to noise ratio in each frequency band.
 *
 * @param st   the status message
 * @param hdr  its header, which names the DID
 * @return the text, ending in a newline unless in scrolling mode
 */
std::string cInertialSenseDisplay::DataToStringGnssStatus(const gnss_status_t& st, const p_data_hdr_t& hdr) {
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

    std::string phase = "?", antenna = "?", flags, step = "?";
    if (const status_field_decode_t* dec = GetStatusDecodeByField("gnssRcvrStatus")) {
        for (const status_subfield_t& sf : dec->subfields) {
            const uint32_t value = (st.status & sf.mask) >> sf.shift;
            if (sf.kind == eStatusSubfieldKind::Enum) {
                for (const status_value_label_t& label : sf.values) {
                    if (label.value != value) continue;
                    (sf.name == "Phase" ? phase : antenna) = label.label;
                }
            } else if (st.status & sf.mask) {
                flags += (flags.empty() ? "" : ", ") + sf.name;
            }
        }
    }
    if (const status_field_decode_t* dec = GetStatusDecodeByField("gnssInitStep")) {
        const std::vector<status_value_label_t>& names = dec->subfields[0].values;
        if (st.initStep < names.size()) step = names[st.initStep].label;
    }
    // The step id means the step being run during init, but the step that failed once the receiver has faulted or is running degraded.
    const bool faulted = (st.status & GNSS_RCVR_STATUS_PHASE_MASK) == GNSS_RCVR_PHASE_FAULT || (st.status & GNSS_RCVR_STATUS_CONFIG_DEGRADED);
    if ((st.status & GNSS_RCVR_STATUS_PHASE_MASK) == GNSS_RCVR_PHASE_RUNNING && (st.status & GNSS_RCVR_STATUS_CONFIG_DEGRADED)) phase += " (with warnings)";
    const char* stepLabel = faulted ? "Fault step" : "Init step";
    if (faulted && st.faultReason != 0) step += " (code " + std::to_string(st.faultReason) + ")";
    if (flags.empty()) flags = "none";
    const int infoLen = (int)strnlen(st.rcvrInfo, sizeof(st.rcvrInfo));

    if (m_displayMode == DMODE_SCROLL) {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms %s, %s %s, %d restarts, %d tracked, %d used, %d dBHz, %d errors, [%s] %.*s", st.timeOfWeekMs, phase.c_str(), faulted ? "fault step" : "step",
                        step.c_str(), st.initCount, st.satsTracked, st.satsUsed, st.cnoUsed, st.rxErrorCount, flags.c_str(), infoLen, st.rcvrInfo);
        return std::string(buf);
    }

    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms  %s  0x%08x\n", st.timeOfWeekMs, phase.c_str(), st.status);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tReceiver: %.*s   Frame errors: %d\n", infoLen, st.rcvrInfo, st.rxErrorCount);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t%s: %s   Restarts: %d   Antenna: %s\n", stepLabel, step.c_str(), st.initCount, antenna.c_str());
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tFlags: %s\n", flags.c_str());
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tSatellites: %d tracked, %d used, mean C/N0 of those used %d dBHz\n", st.satsTracked, st.satsUsed, st.cnoUsed);

    static const char* const constellations[GNSS_STATUS_NUM_CONST] = {"GPS", "SBAS", "Galileo", "BeiDou", "QZSS", "GLONASS", "NavIC"};
    static const char* const bands[GNSS_BAND_COUNT] = {"L1", "L2", "L5", "E5B"};
    for (int c = 0; c < GNSS_STATUS_NUM_CONST; c++) {
        std::string line;
        for (int b = 0; b < GNSS_BAND_COUNT; b++) {
            if (st.band[c][b].count == 0) continue;
            char cell[40];
            SNPRINTF(cell, sizeof(cell), "  %-3s %2d @ %2d dBHz", bands[b], st.band[c][b].count, st.band[c][b].cno);
            line += cell;
        }
        if (!line.empty()) ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t  %-8s%s\n", constellations[c], line.c_str());
    }
    return std::string(buf);
}

std::string cInertialSenseDisplay::DataToStringGnssVersion(const gnss_version_t &ver, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, " Sw-%s Hw-%s",
        ver.swVersion,
        ver.hwVersion);

    for (int i=0; i<GNSS_VER_NUM_EXTENSIONS; i++)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %s", (char*)&(ver.extension[i]));
    }

    if (m_displayMode != DMODE_SCROLL)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

std::string cInertialSenseDisplay::DataToStringGnssPos(const gnss_pos_t &gnss, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);

    return std::string(buf) + DataToStringGnssPos(gnss, m_displayMode != DMODE_SCROLL);
}

std::string cInertialSenseDisplay::DataToStringGnssPos(const gnss_pos_t &gnss, bool full)
{
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

#if DISPLAY_DELTA_TIME==1
    static int lastTimeMs = 0;
    int dtMs = gnss.timeOfWeekMs - lastTimeMs;
    lastTimeMs = gnss.timeOfWeekMs;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %3dms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms", gnss.timeOfWeekMs);
#endif

    if (!full)
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", LLA[%12.7f,%12.7f,%7.1f], %d sats, %4.1f cno, %4.3f hAcc, %4.3f vAcc, %4.3f pDop",
            gnss.lla[0], gnss.lla[1], gnss.lla[2],
            gnss.status&GNSS_STATUS_NUM_SATS_USED_MASK, gnss.cnoMean,
            gnss.hAcc, gnss.vAcc, gnss.pDop);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\tSats: %2d,  ",
            gnss.status&GNSS_STATUS_NUM_SATS_USED_MASK);    // Satellites used in solution
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "Status: 0x%08x (", gnss.status);
        switch (gnss.status&GNSS_STATUS_FIX_MASK)
        {
            default:
            case GNSS_STATUS_FIX_NONE:               ptr += SNPRINTF(ptr, ptrEnd - ptr, "%d", (gnss.status&GNSS_STATUS_FIX_MASK)>>GNSS_STATUS_FIX_BIT_OFFSET);    break;
            case GNSS_STATUS_FIX_2D:                 ptr += SNPRINTF(ptr, ptrEnd - ptr, "2D");           break;
            case GNSS_STATUS_FIX_3D:                 ptr += SNPRINTF(ptr, ptrEnd - ptr, "3D");           break;
            case GNSS_STATUS_FIX_RTK_SINGLE:         ptr += SNPRINTF(ptr, ptrEnd - ptr, "RTK Single");   break;
            case GNSS_STATUS_FIX_RTK_FLOAT:          ptr += SNPRINTF(ptr, ptrEnd - ptr, "RTK Float");    break;
            case GNSS_STATUS_FIX_RTK_FIX:            ptr += SNPRINTF(ptr, ptrEnd - ptr, "RTK FIX");      break;
        }
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ") \thAcc: %.3f m     cno: %3.1f dBHz\n", gnss.hAcc, gnss.cnoMean);    // Position accuracy
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tLLA: ");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_LLA "    ",
            gnss.lla[0],     // GNSS Latitude
            gnss.lla[1],     // GNSS Longitude
            gnss.lla[2]);    // GNSS Ellipsoid altitude (meters)
        bool comma = false;
        if (gnss.status&GNSS_STATUS_FLAGS_GNSS1_RTK_POSITION_ENABLED)
        {
            if (gnss.status&GNSS_STATUS_FLAGS_GNSS1_RTK_RAW_GNSS_DATA_ERROR)  { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Raw error"); }
            switch (gnss.status&GNSS_STATUS_FLAGS_ERROR_MASK)
            {
                case GNSS_STATUS_FLAGS_GNSS1_RTK_BASE_DATA_MISSING:           { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Base missing");    } break;
                case GNSS_STATUS_FLAGS_GNSS1_RTK_BASE_POSITION_MOVING:        { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Moving base");    } break;
                case GNSS_STATUS_FLAGS_GNSS1_RTK_BASE_POSITION_INVALID:       { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Moving invalid, ");    } break;
            }
        }
        if (gnss.status&GNSS_STATUS_FLAGS_GNSS2_RTK_COMPASS_ENABLED)
        {
            if (gnss.status&GNSS_STATUS_FLAGS_GNSS2_RTK_COMPASS_ENABLED)      { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Compassing"); }
        }

        // Spoof/Jamming Dectect
        if (gnss.status2&GNSS_STATUS2_FLAGS_GNSS_JAM_DETECTED)                { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Jam detected, "); };
        if (gnss.status2&GNSS_STATUS2_FLAGS_GNSS_SPOOF_DETECTED)              { AddCommaToString(comma, ptr, ptrEnd); ptr += SNPRINTF(ptr, ptrEnd - ptr, "Spoof detected, "); };

        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

/**
 * @brief Formats GNSS satellite data for display.
 * @param sats The GNSS satellite data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing GNSS satellite information.
 */
std::string cInertialSenseDisplay::DataToStringGnssSat(const gnss_sat_t &sats, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);

    return std::string(buf) + DataToStringGnssSat(sats, m_displayMode != DMODE_SCROLL);
}

/**
 * @brief Formats GNSS satellite data for display, including sky distribution metrics.
 *
 * This function calculates and displays metrics related to the distribution of visible
 * GNSS satellites across the sky. It computes a "center of mass" vector for the satellites
 * and derives a distribution percentage and average azimuth/elevation from it.
 *
 * The distribution percentage is calculated such that a perfectly uniform distribution
 * across the visible hemisphere (satellites spread evenly) results in 100%. A clustered
 * distribution will result in a lower percentage.
 *
 * @param sats The GNSS satellite data structure.
 * @param full If true, provides a more spacious format; otherwise, a single-line format.
 * @return A formatted string containing GNSS satellite information and distribution metrics.
 */
std::string cInertialSenseDisplay::DataToStringGnssSat(const gnss_sat_t &sats, bool full)
{
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    static const int MAX_CONSTELLATIONS = 9;
    static const char* constNames[MAX_CONSTELLATIONS] = { "GNSS", "GPS", "SBS", "GAL", "BEI", "QZS", "GLO", "IRN", "IME" };

#if DISPLAY_DELTA_TIME==1
    static int lastTimeMs = 0;
    int dtMs = gnss.timeOfWeekMs - lastTimeMs;
    lastTimeMs = gnss.timeOfWeekMs;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %3dms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms", sats.timeOfWeekMs);
#endif

    if (1) // !full)
    {   // Single line format
        ixVector3 vec {}, cum {};
        std::map<int, std::pair<int, double>> consts;
        for (int i = 0; i < (int)sats.numSats; i++) {
            std::pair<int, double>& info = consts[sats.sat[i].gnssId];
            info.first++, info.second += sats.sat[i].cno;

            // Calculate a 3D vector from the azimuth/elevation and add it to the cumulative vector
            azelToVec3(sats.sat[i].azim * C_DEG2RAD_F, sats.sat[i].elev * C_DEG2RAD_F, vec);
            add_Vec3_Vec3(cum, cum, vec);
        }
        if (sats.numSats > 0) {
            // Average the cumulative vector to find the center of mass
            mul_Vec3_X(cum, cum, 1.0f / sats.numSats);
        }
        // The magnitude of the average vector indicates how clustered the satellites are.
        // A magnitude of 0.0 is a perfect distribution. A magnitude of 1.0 is a tight cluster.
        // We can convert this to a percentage where 100% is a perfect distribution.
        float mag = MAG_VEC3(cum);
        float dist_percent = _CLAMP( (1.0f - mag) * 200.0f, 0.0f, 100.0f);

        // Normalize the average vector to get the direction of the center of mass
        mul_Vec3_X(cum, cum, RECIPNORM_VEC3(cum));
        float avg_el = asinf(cum[2]) * C_RAD2DEG_F;
        float avg_az = atan2f(cum[0], cum[1]) * C_RAD2DEG_F;
        if (avg_az < 0.0f) {
            avg_az += 360.0f;
        }

        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", Total Sats: %d, Sky Dist: %0.0f%% (az: %0.0f, el: %0.0f)", sats.numSats, dist_percent, avg_az, avg_el);
        for (auto& [id, info] : consts) {
            ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %s [%d sats, %4.1f cno]", constNames[id], info.first, info.second / info.first);
        }
    }
    else
    {   // Spacious format
    }

    // ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    return buf;
}

/**
 * @brief Formats RTK relative position data for display.
 * @param rel The GNSS RTK relative position data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing RTK relative position information.
 */
std::string cInertialSenseDisplay::DataToStringRtkRel(const gnss_rtk_rel_t &rel, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static int lastTimeMs = 0;
    int dtMs = rel.timeOfWeekMs - lastTimeMs;
    lastTimeMs = rel.timeOfWeekMs;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %3dms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms", rel.timeOfWeekMs);
#endif

    if (m_displayMode == DMODE_SCROLL)
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", V2B[%10.3f,%10.3f,%9.2f], %4.1f age, %4.1f arRatio, %4.3f dist, %4.2f bear",
            rel.baseToRoverVector[0], rel.baseToRoverVector[1], rel.baseToRoverVector[2],
            rel.differentialAge, rel.arRatio, rel.baseToRoverDistance, rel.baseToRoverHeading);
    }
    else
    {   // Spacious format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tbaseToRover: ");
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_P3 "\n",
            rel.baseToRoverVector[0],           // Vector to base in ECEF
            rel.baseToRoverVector[1],           // Vector to base in ECEF
            rel.baseToRoverVector[2]);          // Vector to base in ECEF
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tRTK:\tdiffAge:%5.1fs  arRatio: %4.1f  dist:%7.2fm  bear:%6.1f\n",
            rel.differentialAge, rel.arRatio, rel.baseToRoverDistance, rel.baseToRoverHeading*C_RAD2DEG_F);
    }

    return buf;
}

/**
 * @brief Formats GNSS RTK miscellaneous data for display.
 * @param rtk The GNSS RTK miscellaneous data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing GNSS RTK miscellaneous information.
 */
std::string cInertialSenseDisplay::DataToStringRtkMisc(const gnss_rtk_misc_t& rtk, const p_data_hdr_t& hdr)
{
    (void)hdr;
    std::string didName = cISDataMappings::DataName(hdr.id);
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    const char* terminator = (m_displayMode != DMODE_SCROLL ? "\n" : "");
    ptr += SNPRINTF(buf, ptrEnd - ptr, "%s: T=%d, lla[%4.7f,%4.7f,%7.3f], A[%3.3f,%3.3f,%3.3f], AR:%3.3f, dop(g,h,v)[%3.3f,%3.3f,%3.3f] %s",
        didName.c_str(),
        rtk.timeOfWeekMs, rtk.baseLla[0], rtk.baseLla[1], rtk.baseLla[2],
        rtk.accuracyPos[0], rtk.accuracyPos[1], rtk.accuracyPos[2],
        rtk.arThreshold,
        rtk.gDop, rtk.hDop, rtk.vDop,
        terminator);

    if (m_displayMode != DMODE_SCROLL)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

/**
 * @brief Formats raw GNSS data for display.
 * @param raw The raw GNSS data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing raw GNSS information.
 */
std::string cInertialSenseDisplay::DataToStringRawGNSS(const gnss_raw_t& raw, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    const char* terminator = (m_displayMode != DMODE_SCROLL ? "\n" : "");
    ptr += SNPRINTF(buf, ptrEnd - ptr, "RAW GNSS: receiverIndex=%d, type=%d, count=%d   %s",
        raw.receiverIndex, raw.dataType, raw.obsCount, terminator);

    if (m_displayMode != DMODE_SCROLL)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }
    return buf;
}

/**
 * @brief Formats survey-in data for display.
 * @param survey The survey-in data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing survey-in information.
 */
std::string cInertialSenseDisplay::DataToStringSurveyIn(const survey_in_t &survey, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " state: %d ", survey.state);
    switch (survey.state)
    {
        case SURVEY_IN_STATE_OFF:           ptr += SNPRINTF(ptr, ptrEnd - ptr, "(off)");           break;
        case SURVEY_IN_STATE_RUNNING_3D:    ptr += SNPRINTF(ptr, ptrEnd - ptr, "(running 3D)");    break;
        case SURVEY_IN_STATE_RUNNING_FLOAT: ptr += SNPRINTF(ptr, ptrEnd - ptr, "(running Float)"); break;
        case SURVEY_IN_STATE_RUNNING_FIX:   ptr += SNPRINTF(ptr, ptrEnd - ptr, "(running Fix)");   break;
        case SURVEY_IN_STATE_SAVE_POS:      ptr += SNPRINTF(ptr, ptrEnd - ptr, "(saving pos)");    break;
        case SURVEY_IN_STATE_DONE:          ptr += SNPRINTF(ptr, ptrEnd - ptr, "(done)");          break;
    }

    int elapsedTimeMin = survey.elapsedTimeSec / 60;
    int elapsedTimeSec = survey.elapsedTimeSec - (elapsedTimeMin * 60);
    int maxDurationMin = survey.maxDurationSec / 60;
    int maxDurationSec = survey.maxDurationSec - (maxDurationMin * 60);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", elapsed: %d:%02d of %2d:%02d", 
        elapsedTimeMin, elapsedTimeSec, maxDurationMin, maxDurationSec);
    if (m_displayMode != DMODE_SCROLL)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n\thAcc: %4.3f\tlla:", survey.hAccuracy);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, PRINTV3_LLA "\n",
            survey.lla[0],                    // latitude
            survey.lla[1],                    // longitude
            survey.lla[2]);                   // altitude
    }
    else
    {   // Single line format
        ptr += SNPRINTF(ptr, ptrEnd - ptr, ", hAcc: %4.3f ", survey.hAccuracy);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, " lla[%12.7f,%12.7f,%7.1f]",
            survey.lla[0],                    // latitude
            survey.lla[1],                    // longitude
            survey.lla[2]);                   // altitude
    }
    return buf;
}

/**
 * @brief Formats system parameters for display.
 * @param sys The system parameters data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing system parameters.
 */
std::string cInertialSenseDisplay::DataToStringSysParams(const sys_params_t& sys, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static int lastTimeMs = 0;
    int dtMs = sys.timeOfWeekMs - lastTimeMs;
    lastTimeMs = sys.timeOfWeekMs;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %3dms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %dms", sys.timeOfWeekMs);
#endif

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ",%d,%d,%d\n", sys.sampleTaskPeriodMs, sys.navOutputPeriodMs, sys.genFaultCode);

    if (m_displayMode == DMODE_PRETTY)
    {
        ptr = StatusToString(ptr, ptrEnd, sys.insStatus, sys.hdwStatus);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tTemp:  IMU %4.1f C   Baro %4.1f C   MCU %4.1f C   UpTime: %4.1lf s\n", sys.imuTemp, sys.baroTemp, sys.mcuTemp, sys.upTime);
    }

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\tConfig Chksum: 0x%08X\n", sys.flashCfgChecksum);
    return buf;
}

/**
 * @brief Formats system sensor data for display.
 * @param sensors The system sensors data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing system sensor information.
 */
std::string cInertialSenseDisplay::DataToStringSysSensors(const sys_sensors_t& sensors, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime = 0;
    double dtMs = 1000.0*(sensors.time - lastTime);
    lastTime = sensors.time;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", sensors.time);
#endif

    // Single line format
    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", %4.1fC, pqr[%5.1f,%5.1f,%5.1f], acc[%5.1f,%5.1f,%5.1f], mag[%6.2f,%6.2f,%6.2f]",
        sensors.temp,
        sensors.pqr[0] * C_RAD2DEG_F,
        sensors.pqr[1] * C_RAD2DEG_F,
        sensors.pqr[2] * C_RAD2DEG_F,
        sensors.acc[0], sensors.acc[1], sensors.acc[2],
        sensors.mag[0], sensors.mag[1], sensors.mag[2]
);

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", baro[%5.2fkPa, %4.1fC, %7.2fm, %3.1f%% humidity], adc[%3.1fV, %3.1fV, %3.1fV, %3.1fV]",
        sensors.bar, sensors.barTemp, sensors.mslBar, sensors.humidity,
        sensors.vin, sensors.ana1, sensors.ana3, sensors.ana4
);

    if (m_displayMode != DMODE_SCROLL)
    {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}

/**
 * @brief Formats RTOS information for display.
 * @param info The RTOS information structure.
 * @param hdr The data packet header.
 * @return A formatted string containing RTOS information.
 */
std::string cInertialSenseDisplay::DataToStringRTOS(const rtos_info_t& info, const p_data_hdr_t& hdr)
{
    cDataCSV csv;
    std::string csvString;
    csv.DataToStringCSV(hdr, (const uint8_t*)&info, csvString);
    const char* terminator = (m_displayMode != DMODE_SCROLL ? "\n" : "");
    return std::string("RTOS: ") + csvString + terminator;
}

/**
 * @brief Formats GPX RTOS information for display.
 * @param info The GPX RTOS information structure.
 * @param hdr The data packet header.
 * @return A formatted string containing GPX RTOS information.
 */
std::string cInertialSenseDisplay::DataToStringGRTOS(const gpx_rtos_info_t& info, const p_data_hdr_t& hdr)
{
    cDataCSV csv;
    std::string csvString;
    csv.DataToStringCSV(hdr, (const uint8_t*)&info, csvString);
    const char* terminator = (m_displayMode != DMODE_SCROLL ? "\n" : "");
    return std::string("RTOS: ") + csvString + terminator;
}

/**
 * @brief Formats device information for display.
 * @param info The device information structure.
 * @param hdr The data packet header.
 * @return A formatted string containing device information.
 */
std::string cInertialSenseDisplay::DataToStringDevInfo(const dev_info_t &info, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

    return std::string(buf) + " " + DataToStringDevInfo(info, m_displayMode!=DMODE_SCROLL) + (m_displayMode!=DMODE_SCROLL ? "\n" : "");
}

/**
 * @brief Formats device information for display.
 * @param info The device information structure.
 * @param flags Additional flags for formatting.
 * @return A formatted string containing device information.
 */
std::string cInertialSenseDisplay::DataToStringDevInfo(const dev_info_t &info, int flags)
{
    return "" + ISDevice::getName(info) + " " + ISDevice::getFirmwareInfo(info);
}

/**
 * @brief Formats ADC sensor data for display.
 * @param sensorsADC The ADC sensor data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing ADC sensor information.
 */
std::string cInertialSenseDisplay::DataToStringSensorsADC(const sys_sensors_adc_t &sensorsADC, const p_data_hdr_t &hdr) {
    (void) hdr; // hdr is not used

    std::stringstream ss;
    ss << "DID_SENSORS_ADC:";
    ss << std::fixed;
    ss << "time " << std::setprecision(3) << sensorsADC.time << ", ";
    ss << "bar " << std::setprecision(2) << sensorsADC.bar << ", ";
    ss << "barTemp " << std::setprecision(2) << sensorsADC.barTemp << ", ";
    ss << "humidity " << std::setprecision(2) << sensorsADC.humidity << ", ";

    if (m_displayMode != DMODE_SCROLL)
    {   // Spacious format
        ss << "\n";
#define SADC_WIDTH      5
        for (size_t i = 0; i < MAX_IMU_DEVICES; ++i)
        {
            auto &imu = sensorsADC.imu[i];
            ss << "\timu[" << i << "]: " << std::setprecision(0);
            ss << "pqr[" << std::setw(SADC_WIDTH) << imu.pqr[0] << "," << std::setw(SADC_WIDTH) << imu.pqr[1] << "," << std::setw(SADC_WIDTH) << imu.pqr[2] << "], ";
            ss << "acc[" << std::setw(SADC_WIDTH) << imu.acc[0] << "," << std::setw(SADC_WIDTH) << imu.acc[1] << "," << std::setw(SADC_WIDTH) << imu.acc[2] << "], ";
            ss << "temp " << std::setprecision(3) << imu.temp << ",";
        }
        for (size_t i = 0; i < MAX_MAG_DEVICES; ++i)
        {
            auto &mag = sensorsADC.mag[i];
            ss << "mag[" << std::setw(SADC_WIDTH) << mag.mag[0] << "," << std::setw(SADC_WIDTH) << mag.mag[1] << "," << std::setw(SADC_WIDTH) << mag.mag[2] << "], ";
            ss << "\n";
        }
    }
    else
    {
        for (size_t i = 0; i < MAX_IMU_DEVICES; ++i)
        {
            auto &imu = sensorsADC.imu[i];
            ss << "mpu[" << i << "]: " << std::setprecision(0);
            ss << "pqr[" << imu.pqr[0] << "," << imu.pqr[1] << "," << imu.pqr[2] << "], ";
            ss << "acc[" << imu.acc[0] << "," << imu.acc[1] << "," << imu.acc[2] << "], ";
            ss << "temp " << std::setprecision(3) << imu.temp << ",";
        }
        for (size_t i = 0; i < MAX_MAG_DEVICES; ++i)
        {
            auto &mag = sensorsADC.mag[i];
            ss << "mag[" << mag.mag[0] << "," << mag.mag[1] << "," << mag.mag[2] << "], ";
        }
    }

    return ss.str();
}

/**
 * @brief Formats wheel encoder data for display.
 * @param wheel The wheel encoder data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing wheel encoder information.
 */
std::string cInertialSenseDisplay::DataToStringWheelEncoder(const wheel_encoder_t &wheel, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", wheel.timeOfWeek);
#endif

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ", [left,right] (rad) theta[%6.2f,%6.2f]  omega[%5.2f,%5.2f]  wrap[%d,%d]\n",
        wheel.theta_l,          // Left wheel angle
        wheel.theta_r,          // Right wheel angle
        wheel.omega_l,          // Left wheel angular velocity
        wheel.omega_r,          // Right wheel angular velocity
        wheel.wrap_count_l,     // Left wheel angle wrap
        wheel.wrap_count_r      // Right wheel angle wrap
    );
    return buf;
}

/**
 * @brief Formats the specified DID (of type gpx_statys_t) into primary components
 * @param gpxStatus the parsed DID struct to display
 * @param hdr the DID header
 * @return returns a fully formatted string
 */
std::string cInertialSenseDisplay::DataToStringGPXStatus(const gpx_status_t &gpxStatus, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %.3lfs", gpxStatus.timeOfWeekMs / 1000.0);
#endif

    ptr += SNPRINTF(ptr, ptrEnd - ptr, ",  status 0x%08x,  hdwStatus 0x%08x\n", gpxStatus.status, gpxStatus.hdwStatus);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "    gnss1/2:  runState %d/%d,  FwUpState %d/%d,  initState %d/%d\n", 
        gpxStatus.gnssStatus[0].runState,       gpxStatus.gnssStatus[1].runState,
        gpxStatus.gnssStatus[0].fwUpdateState,  gpxStatus.gnssStatus[1].fwUpdateState,
        gpxStatus.gnssStatus[0].initState,      gpxStatus.gnssStatus[1].initState);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "    mcuTemp %0.2lf,  upTime %0.3lf\n", gpxStatus.mcuTemp, gpxStatus.upTime);

    return buf;
}

/**
 * @brief Formats the specified DID (of type debug_array_t) into its array components of
 * 9 integers, 9 floats, and 3 doubles.
 * @param debug the parsed DID struct to display
 * @param hdr the DID header
 * @return returns a fully formatted string
 */
std::string cInertialSenseDisplay::DataToStringDebugArray(const debug_array_t &debug, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n    i[]: ");
    for (int i = 0; i < DEBUG_I_ARRAY_SIZE; i++) {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t%10d", debug.i[i]);
    }

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n    f[]: ");
    for (int i = 0; i < DEBUG_F_ARRAY_SIZE; i++) {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t%10.4f", debug.f[i]);
    }

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n   lf[]: ");
    for (int i = 0; i < DEBUG_LF_ARRAY_SIZE; i++) {
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t%10.4lf", debug.lf[i]);
    }

    return buf;
}

namespace {
constexpr double PORT_MON_BYTES_PER_KIB = 1024.0;  //!< Port monitor sizes and rates are in KiB (1024 bytes, IEC), not KB (1000 bytes); the display labels them KiB and KiB/s
constexpr size_t PORT_MON_KIB_STR_SIZE = 16;       //!< Buffer size for one formatted KiB value, e.g. "4194304" or "0.001"
}  // namespace

/**
 * @brief Formats a byte count as kibibytes (KiB, 1024 bytes per KiB) for the port monitor view.
 *
 * Called by DataToStringPortMonitor() for each port's rx/tx byte totals and byte rates. The display labels the
 * results KiB and KiB/s, the unambiguous IEC name for 1024 bytes, so no other unit note is needed. The value is
 * shown with 4 significant digits and trailing zeros trimmed. Decimals are capped at 3 (x.yyy) and the integer
 * part is never truncated, for example 0.879, 0.293, 1.5, 121.6 and 12345. A nonzero count never displays as 0: it
 * is floored at 0.001, so any traffic at all is visible.
 *
 * @param bytes the byte count (or bytes per second) to format
 * @param str the buffer that receives the null-terminated text
 * @param strSize the size of str in bytes
 * @return the number of characters written, not counting the terminator; 0 if str is null or too small
 */
int cInertialSenseDisplay::FormatKibiBytes(uint32_t bytes, char* str, size_t strSize) {
    if (str == nullptr || strSize == 0) return 0;

    const double kb = (double)bytes / PORT_MON_BYTES_PER_KIB;
    int decimals = 0;  // 4 significant digits, decimals capped at 3 (x.yyy): more decimals for smaller values
    if (kb < 10.0)
        decimals = 3;
    else if (kb < 100.0)
        decimals = 2;
    else if (kb < 1000.0)
        decimals = 1;

    int len = snprintf(str, strSize, "%.*f", decimals, kb);
    if (len < 0 || (size_t)len >= strSize) {
        str[0] = '\0';
        return 0;
    }

    if (decimals > 0) {  // Trim trailing zeros, and the decimal point if nothing follows it
        while (len > 0 && str[len - 1] == '0') str[--len] = '\0';
        if (len > 0 && str[len - 1] == '.') str[--len] = '\0';
    }

    // Safety net: any traffic at all must be visible. Not reachable with whole-byte counts (1 byte already rounds to 0.001), so it only matters if the counters ever become fractional or scaled.
    if (bytes != 0 && strcmp(str, "0") == 0) len = snprintf(str, strSize, "0.001");

    return len;
}

/**
 * @brief Formats the specified DID (of type debug_array_t) into its array components of
 * 9 integers, 9 floats, and 3 doubles.
 * @param debug the parsed DID struct to display
 * @param hdr the DID header
 * @return returns a fully formatted string
 */
std::string cInertialSenseDisplay::DataToStringPortMonitor(const port_monitor_t &portMon, const p_data_hdr_t& hdr)
{
    static const char *portTypeNames[] = { "???", "SER", "USB", "SPI", "I2C", "CAN" };

    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF_ID_NAME(hdr.id);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif

    for (int pIdx = 0; pIdx < portMon.activePorts; pIdx++) {
        if (!portMon.port[pIdx].portInfo)
            continue; // skip unused/invalid ports

        if ((portMon.port[pIdx].portInfo & 0xF0) >= PORT_MON_PORT_TYPE_MAX)
            continue; // skip unused/invalid ports

        int portTypeIdx = (portMon.port[pIdx].portInfo & 0xF0) >> 4;
        int portId = (portMon.port[pIdx].portInfo & 0x0F);

        {   // the status word (see PORT_STATUS__*): decoded, and the raw value after it
            const uint32_t st = portMon.port[pIdx].status;
            char desc[96] = "not reported";
            if (st & PORT_STATUS__REPORTED)
            {
                const int16_t err = (int16_t)((st & PORT_STATUS__ERROR_MASK) >> PORT_STATUS__ERROR_SHIFT);
                int n;
                if (portTypeIdx == (PORT_MON_PORT_TYPE_USB >> 4))   // USB: valid = driver up, enumerated = host configured it, open = host has the COM port open
                    n = SNPRINTF(desc, sizeof(desc), "%s %s", (st & PORT_STATUS__VALID) ? "valid" : "INVALID", (st & PORT_STATUS__OPENED) ? "host open" : (st & PORT_STATUS__ENUMERATED) ? "enumerated, not open" : "no host");
                else
                    n = SNPRINTF(desc, sizeof(desc), "%s %s", (st & PORT_STATUS__VALID) ? "valid" : "INVALID", (st & PORT_STATUS__OPENED) ? "open" : "closed");
                if ((st & PORT_STATUS__ERROR) && n > 0 && n < (int)sizeof(desc)) SNPRINTF(desc + n, sizeof(desc) - n, ", last error %d", err);
            }
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "Port \'%s.%d\' [Status: %s (0x%08x)]\n", portTypeNames[portTypeIdx], portId, desc, st);
        }
        char rxKib[PORT_MON_KIB_STR_SIZE], rxKibps[PORT_MON_KIB_STR_SIZE], txKib[PORT_MON_KIB_STR_SIZE], txKibps[PORT_MON_KIB_STR_SIZE];
        FormatKibiBytes(portMon.port[pIdx].rxBytes, rxKib, sizeof(rxKib));
        FormatKibiBytes(portMon.port[pIdx].rxBytesPerSec, rxKibps, sizeof(rxKibps));
        FormatKibiBytes(portMon.port[pIdx].txBytes, txKib, sizeof(txKib));
        FormatKibiBytes(portMon.port[pIdx].txBytesPerSec, txKibps, sizeof(txKibps));
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\trx:  %s KiB,  %s KiB/s,  %u errors,  %u overflows\n", rxKib, rxKibps, portMon.port[pIdx].rxChecksumErrors, portMon.port[pIdx].rxOverflows);
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\ttx:  %s KiB,  %s KiB/s,  %u dropped,  %u drops\n", txKib, txKibps, portMon.port[pIdx].txBytesDropped, portMon.port[pIdx].txDataDrops);
    }

    return buf;
}

/**
 * @brief Formats event data for display.
 * @param event The event data structure.
 * @param hdr The data packet header.
 * @return A formatted string containing event information.
 */
std::string cInertialSenseDisplay::DataToStringEvent(const did_event_t &event, const p_data_hdr_t& hdr)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    // Print DID
    ptr += SNPRINTF_ID_NAME(hdr.id);

    // Print Time
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "Dev upTime: %fs\n", event.time);

    // print Serial number */
    // event.senderSN;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "Sender SN:%s\n", utils::serialNumberToString(event.senderSN).c_str());

    /** Hardware: 0=Host, 1=uINS, 2=EVB, 3=IMX, 4=GPX (see "Product Hardware ID") */
    // event.senderHdwId;
    switch (event.senderHdwId)
    {
        case IS_HARDWARE_TYPE_IMX:  ptr += SNPRINTF(ptr, ptrEnd - ptr, "HDW Type: IMX\n"); break;
        case IS_HARDWARE_TYPE_GPX:  ptr += SNPRINTF(ptr, ptrEnd - ptr, "HDW Type: GPX\n"); break;
        default:                    ptr += SNPRINTF(ptr, ptrEnd - ptr, "HDW Type: Other\n"); break;
    }

    // print eEventPriority */
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "Piority: %d\n", event.priority);

    // print length
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "Size: %d\n", event.length);

    // print the data
    switch (event.msgTypeID)
    {
        case EVENT_MSG_TYPE_ID_ASCII:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "Data: %s\n", event.data);
            break;
        case EVENT_MSG_TYPE_ID_IMX_MEM_READ:
        case EVENT_MSG_TYPE_ID_GPX_MEM_READ:
            {
                did_event_memResp_t* resp = (did_event_memResp_t*)event.data;

                if (event.msgTypeID == EVENT_MSG_TYPE_ID_IMX_MEM_READ)
                    ptr += SNPRINTF(ptr, ptrEnd - ptr, "EVMI ");
                else
                    ptr += SNPRINTF(ptr, ptrEnd - ptr, "EVMG ");
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "Addr: 0x%08x\n", resp->reqAddr);

                ptr += SNPRINTF(ptr, ptrEnd - ptr, "ADDR\t0x0\t0x01\t0x2\t0x3\t\t0x4\t0x5\t0x6\t0x7\n");
                for (int i = 0; i < EVENT_MEM_REQ_SIZE; i+=8)
                {
                    ptr += SNPRINTF(ptr, ptrEnd - ptr, "0x%02x:\t0x%02x\t0x%02x\t0x%02x\t0x%02x\t\t0x%02x\t0x%02x\t0x%02x\t0x%02x\n", i, resp->data[i], resp->data[i+1], resp->data[i+2], resp->data[i+3], resp->data[i+4], resp->data[i+5], resp->data[i+6], resp->data[i+7]);
                }
            }
            break;
        case EVENT_MSG_TYPE_ID_IMX_DMA_TX_0_INST:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "IMX TDI EV:%d\n", EVENT_MSG_TYPE_ID_IMX_DMA_TX_0_INST);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "inst.CCR:\t0x%08x\n", *(uint32_t*)(&event.data[0]));
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "inst.CNDTR:\t0x%08x\n", *(uint32_t*)&event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "inst.CPAR:\t0x%08x\n", *(uint32_t*)&event.data[8]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "inst.CMAR:\t0x%08x\n", *(uint32_t*)&event.data[12]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ptr_start:\t0x%08x\n", *(uint32_t*)&event.data[16]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ptr_end:\t0x%08x\n", *(uint32_t*)&event.data[20]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "active_tx_len:\t0x%04x\n", *(uint16_t*)&event.data[24]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "done:\t0x%02x\n", event.data[26]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.dir:\t0x%02x\n", event.data[27]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.circular:\t0x%02x\n", event.data[28]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.priority:\t0x%02x\n", event.data[29]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.interrupt:\t0x%02x\n", event.data[30]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.interrupt_priority:\t0x%02x\n", event.data[31]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.dma_chan_sel:\t0x%02x\n", event.data[32]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.parent_type:\t0x%02x\n", event.data[33]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.parent:\t0x%08x\n", *(uint32_t*)&event.data[34]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.periph_reg:\t0x%08x\n", *(uint32_t*)&event.data[38]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.buf:\t0x%08x\n", *(uint32_t*)&event.data[42]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.buf_len:\t0x%04x\n", *(uint16_t*)&event.data[46]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.linear_buf:\t0x%02x\n", event.data[48]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg_tcie_handler:\t0x%08x\n", *(uint32_t*)&event.data[49]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "lastDmaUsed:\t0x%08x\n", *(uint32_t*)&event.data[53]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "overflow:\t0x%02x\n", event.data[57]);
            break;

        case EVENT_MSG_TYPE_ID_IMX_SER0_CFG:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "IMX SC EV:%d\n", EVENT_MSG_TYPE_ID_IMX_SER0_CFG);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.baud:\t0x%08x\n", *(uint32_t*)&event.data[0]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.parity:\t0x%02x\n", event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.stopBits:\t0x%02x\n", event.data[5]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "interrupt:\t0x%02x\n", event.data[6]);
            break;

        case EVENT_MSG_TYPE_ID_GPX_DMA_RX_0_INST:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GPX RDI EV:%d\n", EVENT_MSG_TYPE_ID_GPX_DMA_RX_0_INST);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CLBAR:\t0x%08x\n", *(uint32_t*)&event.data[0]);
            //res1 [2]
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CFCR:\t0x%08x\n", *(uint32_t*)&event.data[12]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CSR:\t0x%08x\n", *(uint32_t*)&event.data[16]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CCR:\t0x%08x\n", *(uint32_t*)&event.data[20]);
            // res 2 [10]
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CTR1:\t0x%08x\n", *(uint32_t*)&event.data[64]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CTR2:\t0x%08x\n", *(uint32_t*)&event.data[68]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CBR1:\t0x%08x\n", *(uint32_t*)&event.data[72]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CSAR:\t0x%08x\n", *(uint32_t*)&event.data[76]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CDAR:\t0x%08x\n", *(uint32_t*)&event.data[80]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CTR3:\t0x%08x\n", *(uint32_t*)&event.data[84]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CBR2:\t0x%08x\n", *(uint32_t*)&event.data[88]);
            // res 3 [8]
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CLLR:\t0x%08x\n", *(uint32_t*)&event.data[124]);
            break;

        case EVENT_MSG_TYPE_ID_GPX_SER0_REG:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GPX SR EV:%d\n", EVENT_MSG_TYPE_ID_GPX_SER0_REG);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CR1:\t0x%08x\n", *(uint32_t*)&event.data[0]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CR2:\t0x%08x\n", *(uint32_t*)&event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "CR3:\t0x%08x\n", *(uint32_t*)&event.data[8]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "BRR:\t0x%08x\n", *(uint32_t*)&event.data[12]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GTPR:\t0x%08x\n", *(uint32_t*)&event.data[16]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "RTOR:\t0x%08x\n", *(uint32_t*)&event.data[20]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "RQR:\t0x%08x\n", *(uint32_t*)&event.data[24]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ISR:\t0x%08x\n", *(uint32_t*)&event.data[28]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ICR:\t0x%08x\n", *(uint32_t*)&event.data[32]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "RDR:\t0x%08x\n", *(uint32_t*)&event.data[36]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "TDR:\t0x%08x\n", *(uint32_t*)&event.data[40]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "PRESC:\t0x%08x\n", *(uint32_t*)&event.data[44]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "AUTOCR:\t0x%08x\n", *(uint32_t*)&event.data[48]);
            break;

        case EVENT_MSG_TYPE_ID_GPX_SER0_CFG:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GPX SC EV:%d\n", EVENT_MSG_TYPE_ID_GPX_SER0_CFG);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.baud:\t\t0x%08x\n", *(uint32_t*)&event.data[0]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.parity:\t\t0x%02x\n", event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "coding.stopBits:\t0x%02x\n", event.data[5]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "interrupt:\t\t0x%02x\n", event.data[6]);
            break;

        case EVENT_MSG_TYPE_ID_GPX_DMA_RX_0_CHAN:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GPX DRC EV:%d\n", EVENT_MSG_TYPE_ID_GPX_DMA_RX_0_CHAN);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "instance:\t\t0x%08x\n", *(uint32_t*)&event.data[0]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ptr_start:\t\t0x%08x\n", *(uint32_t*)&event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ptr_end:\t\t0x%08x\n", *(uint32_t*)&event.data[8]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.parent:\t\t0x%08x\n", *(uint32_t*)&event.data[12]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.mode:\t\t0x%02x\n", event.data[16]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.tc_handler:\t\t0x%08x\n", *(uint32_t*)&event.data[17]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.interrupt:\t\t0x%02x\n", event.data[24]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.interrupt_priority:\t0x%02x\n", event.data[25]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.priority:\t\t0x%02x\n", event.data[26]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.request_num:\t0x%02x\n", event.data[27]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.periph_reg:\t\t0x%08x\n", *(uint32_t*)&event.data[28]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.buf:\t\t0x%08x\n", *(uint32_t*)&event.data[32]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "cfg.buf_len:\t\t0x%04x\n", *(uint16_t*)&event.data[36]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx:\t\t\t0x%08x\n", *(uint32_t*)&event.data[38]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[1]:\t0x%08x\n", *(uint32_t*)&event.data[42]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[2]:\t0x%08x\n", *(uint32_t*)&event.data[46]);

            //ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx:\t\t\t0x%08x\n", *(uint32_t*)&event.data[52]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[1]:\t0x%08x\n", *(uint32_t*)&event.data[56]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[2]:\t0x%08x\n", *(uint32_t*)&event.data[60]);

            //ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx:\t\t\t0x%08x\n", *(uint32_t*)&event.data[64]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[1]:\t0x%08x\n", *(uint32_t*)&event.data[68]);
            // ptr += SNPRINTF(ptr, ptrEnd - ptr, "lli.rx[2]:\t0x%08x\n", *(uint32_t*)&event.data[72]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "txState.active_tx_len:\t0x%04x\n", *(uint16_t*)&event.data[73]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "txState.lli_head:\t0x%08x\n", *(uint32_t*)&event.data[77]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "txState.lli_tail:\t0x%08x\n", *(uint32_t*)&event.data[81]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "txState.dma_running:\t0x%02x\n", event.data[88]);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "lastDmaUsed:\t\t0x%08x\n", *(uint32_t*)&event.data[92]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "overflow:\t\t0x%02x\n", event.data[96]);
            break;

        case EVENT_MSG_TYPE_ID_GPX_GPIO_RX_0_REG:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "GPX GPR EV:%d\n", EVENT_MSG_TYPE_ID_GPX_GPIO_RX_0_REG);

            ptr += SNPRINTF(ptr, ptrEnd - ptr, "MODER:\t\t0x%08x\n", *(uint32_t*)&event.data[0]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "OTYPER:\t\t0x%08x\n", *(uint32_t*)&event.data[4]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "OSPEEDR:\t0x%08x\n", *(uint32_t*)&event.data[8]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "PUPDR:\t\t0x%08x\n", *(uint32_t*)&event.data[12]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "IDR:\t\t0x%08x\n", *(uint32_t*)&event.data[16]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "ODR:\t\t0x%08x\n", *(uint32_t*)&event.data[20]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "BSRR:\t\t0x%08x\n", *(uint32_t*)&event.data[24]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "LCKR:\t\t0x%08x\n", *(uint32_t*)&event.data[28]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "AFR[0]:\t\t0x%08x\n", *(uint32_t*)&event.data[32]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "AFR[1]:\t\t0x%08x\n", *(uint32_t*)&event.data[36]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "BRR:\t\t0x%08x\n", *(uint32_t*)&event.data[40]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "HSLVR:\t\t0x%08x\n", *(uint32_t*)&event.data[44]);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "SECCFGR:\t0x%08x\n", *(uint32_t*)&event.data[48]);
            break;

        default:
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "MSG_ID: %d\n", event.msgTypeID);
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t0x0\t0x01\t0x2\t0x3\t\t0x4\t0x5\t0x6\t0x7\n");
            for (int i = 0; ((i < event.length) && (ptr < ptrEnd)); i+=8)
            {
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "0x%02x:\t0x%02x\t0x%02x\t0x%02x\t0x%02x\t\t0x%02x\t0x%02x\t0x%02x\t0x%02x\n", i, event.data[i], event.data[i+1], event.data[i+2], event.data[i+3], event.data[i+4], event.data[i+5], event.data[i+6], event.data[i+7]);
            }
            break;
    }

    return buf;
}

/**
 * @brief Formats the specified DID's raw data as a "hexadecimal view". This can be used with any DID that is not
 * otherwise supported.
 * @param raw_data a pointer to the raw DID byte stream
 * @param hdr the DID header
 * @param bytesPerLine the number of hexadecimal bytes to print per line.
 * @return returns a fully formatted string
 */
std::string cInertialSenseDisplay::DataToStringRawHex(const char *raw_data, const p_data_hdr_t& hdr, int bytesPerLine)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    ptr += SNPRINTF(ptr, ptrEnd - ptr, "(%d) %s (RAW):", hdr.id, cISDataMappings::DataName(hdr.id));

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    int lines = hdr.size / bytesPerLine;
    for (int j = 0; j < lines; j++) {
        int linelen = (j == lines-1) ? hdr.size % bytesPerLine : bytesPerLine;
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\t");
        for (int i = 0; i < linelen; i++) {
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "%02x ", (uint8_t)raw_data[(j * bytesPerLine) + i]);
        }
        ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    }

    return buf;
}


/**
 * @brief Formats the specified DID's raw data as a "hexidecimal view". This can be used with any DID that is not
 * otherwise supported.
 * @param raw_data a pointer to the raw DID byte stream
 * @param hdr the DID header
 * @param bytesPerLine the number of hexadecimal bytes to print per line.
 * @return returns a fully formatted string
 */
std::string cInertialSenseDisplay::DataToStringPacket(const char *raw_data, const p_data_hdr_t& hdr, int bytesPerLine, bool colorize = true)
{
    (void)hdr;
    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;

    #define BLACK   "\u001b[30m"
    #define RED     "\u001b[31m"
    #define GREEN   "\u001b[32m"
    #define YELLOW  "\u001b[33m"
    #define BLUE    "\u001b[34m"
    #define MAGENTA "\u001b[35m"
    #define CYAN    "\u001b[36m"
    #define WHITE   "\u001b[37m"
    #define RESET   "\u001b[0m"

    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[PREAMB] " GREEN "49 EF ");
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Flags: " YELLOW "%s" BLUE "] " GREEN "?? ", "?");
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Id: " YELLOW "%s" BLUE "] " GREEN "%02x ", cISDataMappings::DataName(hdr.id), hdr.id);
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Size: " YELLOW "%u" BLUE "] " GREEN "%02x %02x ", hdr.size, ((hdr.size >> 8) & 0xFF), (hdr.size & 0xFF));
    ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "[Offset: " YELLOW "%u" BLUE "] " GREEN "%02x %02x", hdr.offset, ((hdr.offset >> 8) & 0xFF), (hdr.offset & 0xFF));

#if DISPLAY_DELTA_TIME==1
    static double lastTime[2] = { 0 };
    double dtMs = 1000.0*(wheel.timeOfWeek - lastTime[i]);
    lastTime[i] = wheel.timeOfWeek;
    ptr += SNPRINTF(ptr, ptrEnd - ptr, " %4.1lfms", dtMs);
#else
#endif
    ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
    int lines = (hdr.size / bytesPerLine) + 1;
    for (int j = 0; j < lines; j++) {
        int linelen = (j == lines-1) ? hdr.size % bytesPerLine : bytesPerLine;
        if (linelen > 0) {
            if (j == 0)
                ptr += SNPRINTF(ptr, ptrEnd - ptr, BLUE "  [DATA] " GREEN);
            else
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "         ");

            for (int i = 0; i < linelen; i++) {
                ptr += SNPRINTF(ptr, ptrEnd - ptr, "%02x ", (uint8_t) raw_data[(j * bytesPerLine) + i]);
            }
            ptr += SNPRINTF(ptr, ptrEnd - ptr, "\n");
        }
    }
    ptr += SNPRINTF(ptr, ptrEnd - ptr, RESET);

    return buf;
}


#define DISPLAY_SNPRINTF(f_, ...)    {ptr += SNPRINTF(ptr, ptrEnd - ptr, (f_), ##__VA_ARGS__);}
#define DTS_VALUE_FORMAT    "%22s "

/**
 * @brief Converts generic data to a formatted string.
 * @param data Pointer to the data packet.
 * @return A formatted string representation of the generic data.
 */
std::string cInertialSenseDisplay::DataToStringGeneric(const p_data_t* data)
{
    const map_name_to_info_t *mapInfo = cISDataMappings::NameToInfoMap(data->hdr.id);

    uDatasets d = {};
    copyDataPToStructP(&d, data, sizeof(d));

    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    DISPLAY_SNPRINTF("(%3d) %s:      W up, S down\n", data->hdr.id, cISDataMappings::DataName(data->hdr.id));

    data_mapping_string_t tmp;
    for (map_name_to_info_t::const_iterator it = mapInfo->begin(); it != mapInfo->end(); it++)
    {
        // Print value
        cISDataMappings::DataToString(it->second, &(data->hdr), (uint8_t*)&d, tmp);
        DISPLAY_SNPRINTF(DTS_VALUE_FORMAT, tmp);

        // Print value name
        DISPLAY_SNPRINTF("  %s\n", it->first.c_str());
    }

    return buf;
}

/**
 * @brief Converts a dataset to a formatted string for editing or display.
 * @param data Pointer to the data packet.
 * @return A formatted string representation of the dataset.
 */
std::string cInertialSenseDisplay::DatasetToString(const p_data_t* data)
{
    if (m_editData.mapInfo == NULL || data == NULL ||
        data->ptr == NULL || data->hdr.id == 0 || data->hdr.size == 0)
    {
        return "";
    }

    uDatasets d = {};
    copyDataPToStructP(&d, data, sizeof(d));

    char buf[BUF_SIZE];
    char* ptr = buf;
    char* ptrEnd = buf + BUF_SIZE;
    DISPLAY_SNPRINTF("(%3d) %s:      \n", data->hdr.id, cISDataMappings::DataName(data->hdr.id));

    if (m_editData.mapInfo->empty())
    {
        DISPLAY_SNPRINTF("(output not defined)\n");    // Data to string not defined in either ISDataMappings.cpp or ISDisplay.cpp
    }
    else
    {
        DISPLAY_SNPRINTF("W up, S down\n");

        data_mapping_string_t tmp;
        for (map_name_to_info_t::const_iterator it = m_editData.mapInfoBegin; it != m_editData.mapInfoEnd; it++)
        {
            if (it == m_editData.mapInfoEnd)
                break;

            const data_info_t& info = it->second;

        if (info.arraySize)
            {   // Array
            for (uint32_t i=0; i < info.arraySize; i++)
                {
                    // Print value
                    if (it == m_editData.mapInfoSelection && m_editData.editEnabled && (i == m_editData.selectionArrayIdx))
                    {   // Show keyboard value
                        DISPLAY_SNPRINTF(DTS_VALUE_FORMAT, m_editData.field.c_str());
                    }
                    else
                    {   // Show received value
                        cISDataMappings::DataToString(info, &(data->hdr), (uint8_t*)&d, tmp, i, info.elementSize);
                        DISPLAY_SNPRINTF(DTS_VALUE_FORMAT, tmp);
                    }

                    // Print selection marker
                    if ((it == m_editData.mapInfoSelection) && (i == m_editData.selectionArrayIdx))
                    {
                        if (m_editData.editEnabled) { DISPLAY_SNPRINTF("X"); }
                        else                        { DISPLAY_SNPRINTF("*"); }
                    }
                    else
                    {
                        DISPLAY_SNPRINTF(" ");
                    }

                    // Print value name
                    DISPLAY_SNPRINTF(" %s[%d]\n", it->first.c_str(), i);
                }
            }
            else
            {   // Single element

                // Print value
                if (it == m_editData.mapInfoSelection && m_editData.editEnabled)
                {   // Show keyboard value
                    DISPLAY_SNPRINTF(DTS_VALUE_FORMAT, m_editData.field.c_str());
                }
                else
                {   // Show received value
                    cISDataMappings::DataToString(info, &(data->hdr), (uint8_t*)&d, tmp);
                    DISPLAY_SNPRINTF(DTS_VALUE_FORMAT, tmp);
                }

                // Print selection marker
                if (it == m_editData.mapInfoSelection)
                {
                    if (m_editData.editEnabled) { DISPLAY_SNPRINTF("X"); }
                    else                        { DISPLAY_SNPRINTF("*"); }
                }
                else
                {
                    DISPLAY_SNPRINTF(" ");
                }

                // Print value name
                DISPLAY_SNPRINTF(" %s\n", it->first.c_str());
            }
        }
    }

    return buf;
}


/**
 * @brief Handles keyboard input for interactive display modes.
 */
void cInertialSenseDisplay::GetKeyboardInput()
{
    int c = 0;

    if (KeyboardHit())
    {   // Keyboard was pressed
        c = GetChar();
    }

    if (c == 0)
    {   // No keyboard inputs
        return;
    }

    // Keyboard was pressed
    c = tolower(c);

    if ((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || c == '.' || c == '-')
    {   // Number
        if (!m_editData.readOnlyMode)
        {
            m_editData.field += (char)c;
            m_editData.editEnabled = true;
        }
    }
    else switch (c)
    {
        case 8:     // Backspace
        case 127:   // Delete
            if (!m_editData.readOnlyMode)
                m_editData.field.pop_back();
            break;
        case 10:
        case 13:    // Enter    // Convert string to number
            if (!m_editData.readOnlyMode && m_editData.editEnabled)
            {
                // val = std::stof(m_editData.field);
                m_editData.info = m_editData.mapInfoSelection->second;
                int radix = (m_editData.info.flags == DATA_FLAGS_DISPLAY_HEX ? 16 : 10);
                cISDataMappings::StringToVariable(m_editData.field.c_str(), (int)m_editData.field.length(), m_editData.data, m_editData.info.type, m_editData.info.size, radix);
                m_editData.uploadNeeded = true;

                // Copy data into local Rx buffer
                int hdrPos = static_cast<int>(m_editData.pData.hdr.size + m_editData.pData.hdr.offset);
                int infoPos = static_cast<int>(m_editData.info.size + m_editData.info.offset);
                if ((m_editData.pData.hdr.id == m_editData.did) && (hdrPos >= infoPos))
                {
                    memcpy(m_editData.pData.ptr + m_editData.info.offset + m_editData.selectionArrayIdx * m_editData.info.elementSize, m_editData.data, m_editData.info.elementSize);
                }
            }
            StopEditing();
            break;
        case 27:    // Escape
            StopEditing();
            break;

        case 'w': VarSelectDecrement(); m_editData.field.clear(); break;    // up
        case 's': VarSelectIncrement(); m_editData.field.clear(); break;    // down

        case 3:     // Ctrl-C
        case 'q':
            SetExitProgram();
            break;
    }
}


/**
 * @brief Selects a dataset for editing.
 * @param did The Data ID of the dataset to edit.
 * @param readOnlyMode If true, the dataset cannot be modified.
 */
void cInertialSenseDisplay::SelectEditDataset(int did, bool readOnlyMode)
{
    m_editData.readOnlyMode = readOnlyMode;
    m_editData.did = did;
    m_editData.mapInfo = cISDataMappings::NameToInfoMap(did);
    m_editData.mapInfoBegin = m_editData.mapInfo->begin();
    m_editData.mapInfoEnd = m_editData.mapInfo->end();
    m_editData.mapInfoSelection = m_editData.mapInfo->begin();
    m_editData.selectionArrayIdx = 0;

    // Set m_editData.mapInfoBegin to end or DATASET_VIEW_NUM_ROWSth element, whichever is smaller.
    int i=0;
    for (map_name_to_info_t::const_iterator it = m_editData.mapInfo->begin(); it != m_editData.mapInfo->end();)
    {
        if (++i>DATASET_VIEW_NUM_ROWS)
        {
            break;
        }

        m_editData.mapInfoEnd = ++it;
    }

    if (!readOnlyMode)
    {
        SetDisplayMode(cInertialSenseDisplay::DMODE_EDIT);
    }

#if 0    // Disabled because it causes zeros to be read on the single did (i.e. -did 1=0)
    // Stuff zeros in so that write-only datasets will appear
    p_data_t data = {};
    data.hdr.id = did;
    data.hdr.size = cISDataMappings::DataSize(did);
    uint8_t buf[MAX_MSG_SIZE] = {0};
    data.ptr = buf;
    ProcessData(&data);
#endif
}


/**
 * @brief Increments the selected variable for editing.
 */
void cInertialSenseDisplay::VarSelectIncrement()
{
    if (m_editData.mapInfo == NULL)
    {
        return;
    }

    const data_info_t& info = m_editData.mapInfoSelection->second;
    if (info.arraySize)
    {   // Array
        if (m_editData.selectionArrayIdx < (info.arraySize-1))
        {
            m_editData.selectionArrayIdx++;
            return;
        }        
    }
    
    map_name_to_info_t::const_iterator mapInfoEnd = m_editData.mapInfoEnd;
    if (m_editData.mapInfoSelection != --(mapInfoEnd))
    {
        m_editData.mapInfoSelection++;
        m_editData.selectionArrayIdx = 0;
    }
    else if (m_editData.mapInfoEnd != m_editData.mapInfo->end())
    {
        m_editData.mapInfoBegin++;
        m_editData.mapInfoEnd++;
        m_editData.mapInfoSelection++;
        m_editData.selectionArrayIdx = 0;
        Clear();
    }

    m_editData.editEnabled = false;
}


/**
 * @brief Decrements the selected variable for editing.
 */
void cInertialSenseDisplay::VarSelectDecrement()
{ 
    if (m_editData.mapInfo == NULL)
    {
        return;
    }

    const data_info_t& info = m_editData.mapInfoSelection->second;
    if (info.arraySize)
    {   // Array
        if (m_editData.selectionArrayIdx > 0)
        {
            m_editData.selectionArrayIdx--;
            return;
        }        
    }

    if (m_editData.mapInfoSelection != m_editData.mapInfoBegin)
    {
        m_editData.mapInfoSelection--;
        m_editData.selectionArrayIdx = (m_editData.mapInfoSelection->second.arraySize-1);
    }
    else if (m_editData.mapInfoBegin != m_editData.mapInfo->begin())
    {
        m_editData.mapInfoBegin--;
        m_editData.mapInfoEnd--;
        m_editData.mapInfoSelection--;
        m_editData.selectionArrayIdx = (m_editData.mapInfoSelection->second.arraySize-1);
        Clear();
    }

    m_editData.editEnabled = false;
}


/**
 * @brief Stops the current editing session.
 */
void cInertialSenseDisplay::StopEditing()
{
    m_editData.editEnabled = false;
    m_editData.field.clear();
}


/**
 * @brief Manipulator to turn on bold text in the output stream.
 * @param os The output stream.
 * @return The output stream with bold formatting enabled.
 */
std::ostream& boldOn(std::ostream& os)
{

#if PLATFORM_IS_WINDOWS

    return os;

#else

    return os << "\033[1m";

#endif

}

/**
 * @brief Manipulator to turn off bold text in the output stream.
 * @param os The output stream.
 * @return The output stream with bold formatting disabled.
 */
std::ostream& boldOff(std::ostream& os)
{

#if PLATFORM_IS_WINDOWS

    return os;

#else

    return os << "\033[0m";

#endif

}

// Bold on with newline
/**
 * @brief Manipulator to add a newline and turn on bold text.
 * @param os The output stream.
 * @return The output stream with a newline and bold formatting enabled.
 */
std::ostream& endlbOn(std::ostream& os)
{

#if PLATFORM_IS_WINDOWS

    return os << endl;

#else

    return os << std::endl << boldOn;

#endif

}

// Bold off with newline
/**
 * @brief Manipulator to add a newline and turn off bold text.
 * @param os The output stream.
 * @return The output stream with a newline and bold formatting disabled.
 */
std::ostream& endlbOff(std::ostream& os)
{

#if PLATFORM_IS_WINDOWS

    return os << endl;

#else

    return os << std::endl << boldOff;

#endif

}
