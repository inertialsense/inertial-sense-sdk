/**
 * @file TcpServerPortFactory.cpp
 * @brief This is a PortFactory which binds a socket listener to a specified server port, and creates new tcpPorts for each
 *  incoming connection request on that port. This class ideally is a base class for specific services which listen on specific
 *  ports. For example, a Rtcm3ServicePortFactory might extend TcpServerPortFactory to handle incoming connections and bind
 *  the requesting client to the source device.
 *
 * The factory tracks every accepted connection in knownSockets until it is released, whether or not it was bound to a
 * port, so that shutdown and destruction close each descriptor exactly once.
 *
 * @author Kyle Mallory on 10/17/25.
 * @copyright Copyright (c) 2025-2026 Inertial Sense, Inc. All rights reserved.
 */

#include "TcpServerPortFactory.h"

#include "util/util.h"

#include "PortManager.h"


/**
 * TCP Server Port Factory implements a tcp socket listener, which then creates new "discoverable" ports when an incoming
 * connection request is made on the listening tcp port.
 * @param portCallback The function to callback into to indicate that this port has been "found"
 * @param pattern The URL to validate and "discover"
 * @param pType Ignored
 */
void TcpServerPortFactory::locatePorts(std::function<void(PortFactory*, uint16_t, std::string)> portCallback, const std::string& pattern, uint16_t pType) {

    if (!listen_fd)
        startListening();

    processPendingConnections([&](const socket_entry_t& e) {
        // The base TCP Port Factory doesn't provide a discovery service, but we must still "locate" any ports we determine are valid
        if (validatePort(e.portName, PORT_TYPE__TCP)) {
            portCallback(this, PORT_TYPE__TCP, e.portName);
        }
    });
}

/**
 * This function parses and creates a new port_handle_t repersenting a TCP Port
 * when passed a URL in the format tcp://ipAddr:port to pName and a pType of PORT_TYPE__TCP | PORT_TYPE__COMM
 * @param pName The URL and name of the new port to bind a port_handle_to
 * @param pType The port type requested to be generated
 * @return A port_handle_t bound to the newly created TCP port for the connection pName represents
 */
port_handle_t TcpServerPortFactory::bindPort(const std::string& pName, uint16_t pType) {
    if (!validatePort(pName, pType)) {
        return nullptr;
    }

    // Parse pName for address
    const utils::UriParts url = utils::parseUri(pName);
    if (url.scheme != "tcp" || !url.hasPort() || !url.hasHost()) {
        return nullptr;
    }

    // locate this port name in our list of known sockets
    for (auto& e : knownSockets) {
        if (e.portName == pName) {
            // all the socket management/setup has already been done - we just need to create a tcpPort tied to the socket and name
            auto* tcpPort = new tcp_port_t;
            *tcpPort = {};
            e.port = (port_handle_t)tcpPort;
            auto id = static_cast<uint16_t>(PortManager::getInstance().getPortCount());
            tcpPortInitWithSocket(e.port, id, pType, e.portName.c_str(), e.socket, this->factoryOptions.portDefaultBlocking);
            return e.port;
        }
    }
    return nullptr;
}

/**
 * Releases and frees the memory used by this port
 * @param port The TCP Port handle to deinitialize
 * @return True if successful, false otherwise
 */
bool TcpServerPortFactory::releasePort(port_handle_t port) {
    if (!port) {
        return false;
    }

    log_debug(IS_LOG_PORT_FACTORY, "Releasing TCP/network port '%s'", portName(port));

    for (auto it = knownSockets.begin(); it != knownSockets.end(); it++) {
        if (it->port == port) {
            knownSockets.erase(it);
            break;  // once we erase ourselves, we can't iterate anymore, so exit the for-loop
        }
    }
    tcpPortDelete(port);
    delete static_cast<tcp_port_t*>(port);

    return true;
}

/**
 * Validate that a provided pName can create a TCP Port
 * @param pName The URL to validate starting with tcp://
 * @param pType Must be PORT_TYPE__TCP
 * @return True if port can be created, false otherwise
 */
bool TcpServerPortFactory::validatePort(const std::string& pName, uint16_t pType) {
    const utils::UriParts url = utils::parseUri(pName);
    if (url.scheme != "tcp" || !url.hasPort() || !url.hasHost()) {
        return false;
    }
    const std::string& uriHost = url.host;
    const std::string uriPort = std::to_string(url.port);

    if ((pType & PORT_TYPE__TCP) != PORT_TYPE__TCP) {
        return false;
    }

    sockaddr_storage addr = {};
    if (inet_pton(AF_INET, uriHost.c_str(), &addr)) {
        return true;
    }
    if (inet_pton(AF_INET6, uriHost.c_str(), &addr)) {
        return true;
    }
    struct addrinfo hints = {}, *dns_addr;
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_protocol = IPPROTO_TCP;
    if (getaddrinfo(uriHost.c_str(), uriPort.c_str(), &hints, &dns_addr) == 0) {
        freeaddrinfo(dns_addr);
        return true;
    }

    return false;
}

void TcpServerPortFactory::recordListenError(eTcpListenErrorContext context) {
#ifdef PLATFORM_IS_WINDOWS
    const int err = WSAGetLastError();
#else
    const int err = errno;
#endif
    lastListenError = { context, err };     // capture before any cleanup so close() can't clobber the code
    log_error(IS_LOG_PORT_FACTORY, "TcpServerPortFactory: listener setup failed (context %d, error %d)", (int)context, err);
}

bool TcpServerPortFactory::startListening() {
    struct sockaddr_in serveraddr; /* server's addr */

    // Idempotent: if we already have an open listener, don't create a second socket.  Doing so would
    // overwrite listen_fd, orphan the live listener, and fail to re-bind the (already in-use) port.
    if (listen_fd > 0)
        return true;

    lastListenError = { TCP_LISTEN_CTX__NONE, 0 };  // fresh attempt; recordListenError() repopulates this on failure

    if (factoryOptions.listeningAddr.sin_addr.s_addr == INADDR_NONE) {
        // configure() could not parse the requested address.  Refuse to listen rather than fall back to every interface.
#ifdef PLATFORM_IS_WINDOWS
        WSASetLastError(WSAEADDRNOTAVAIL);
#else
        errno = EADDRNOTAVAIL;
#endif
        recordListenError(TCP_LISTEN_CTX__BIND);
        return false;
    }

    // socket: create the parent socket
    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd < 0) {
        recordListenError(TCP_LISTEN_CTX__SOCKET);
        listen_fd = 0;          // nothing valid to retain; leave a clean state for the next attempt
        return false;   // ERROR opening socket;
    }

#ifdef PLATFORM_IS_WINDOWS
    // setsockopt: Handy debugging trick that lets us rerun the server immediately after we kill it;
    // otherwise we have to wait about 20 secs.  Eliminates "ERROR on binding: Address already in use" error.
    int optval = 1;  /* flag value for setsockopt */
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, (char*)&optval , sizeof(int));

    DWORD nonBlocking = 1;
    if (ioctlsocket(listen_fd, FIONBIO, &nonBlocking) != 0) {
        recordListenError(TCP_LISTEN_CTX__NONBLOCK);
        stopListening();        // tear the half-open socket down so the next call starts clean
        return false; // Error setting non-blocking flag
    }
#else
    // setsockopt: Handy debugging trick that lets us rerun the server immediately after we kill it;
    // otherwise we have to wait about 20 secs.  Eliminates "ERROR on binding: Address already in use" error.
    int optval = 1;  /* flag value for setsockopt */
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, (void*)&optval , sizeof(int));

    // Get the current flags for the socket file descript
    int flags;
    if ((flags = fcntl(listen_fd, F_GETFL, 0)) == -1) {
        recordListenError(TCP_LISTEN_CTX__GETFLAGS);
        stopListening();        // tear the half-open socket down so the next call starts clean
        return false; // Error getting flags
    }

    // Add the O_NONBLOCK flag to the current flags
    if (fcntl(listen_fd, F_SETFL, flags | O_NONBLOCK) == -1) {
        recordListenError(TCP_LISTEN_CTX__NONBLOCK);
        stopListening();        // tear the half-open socket down so the next call starts clean
        return false; // Error setting non-blocking flag
    }
#endif

    // build the server's Internet address
    memset((char *) &serveraddr, 0, sizeof(serveraddr));
    serveraddr.sin_family = AF_INET;                                            // this is an Internet address
    serveraddr.sin_addr = factoryOptions.listeningAddr.sin_addr;                // the configured interface address (0.0.0.0 listens on every interface)
    serveraddr.sin_port = htons((unsigned short)factoryOptions.listenerPort);   // this is the port we will listen on

    // bind: associate the parent socket with a port
    if (bind(listen_fd, (struct sockaddr *) &serveraddr, sizeof(serveraddr)) < 0) {
        recordListenError(TCP_LISTEN_CTX__BIND);
        stopListening();        // tear the half-open socket down so the next call starts clean
        return false; // ERROR on binding
    }

    // listen: make this socket ready to accept connection requests
    if (listen(listen_fd, factoryOptions.maxConnections) < 0) { /* allow factoryOptions.maxConnections (default 10) requests to queue up */
        recordListenError(TCP_LISTEN_CTX__LISTEN);
        stopListening();        // tear the half-open socket down so the next call starts clean
        return false; // ERROR on listen
    }

    return true;
}

void TcpServerPortFactory::stopListening() {
    if (listen_fd > 0) {
#ifdef PLATFORM_IS_WINDOWS
        closesocket(listen_fd);
#else
        close(listen_fd);
#endif
        listen_fd = 0;
    }
}

/**
 * Shuts down (SHUT_RDWR) and closes every currently-accepted client socket.
 *
 * A socket bound to a port is closed through portClose() and its entry is kept, so the destructor can still release
 * that port. A socket never bound to a port is closed here directly, and its entry is removed: otherwise a later call,
 * or the destructor, would close the same descriptor again, and by then the descriptor number may belong to an
 * unrelated file or socket. Calling this more than once is therefore safe.
 */
void TcpServerPortFactory::shutdownAllClients() {
    for (auto it = knownSockets.begin(); it != knownSockets.end();) {
#ifdef PLATFORM_IS_WINDOWS
        shutdown(it->socket, SD_BOTH);
#else
        shutdown(it->socket, SHUT_RDWR);
#endif
        if (it->port) {
            portClose(it->port);
            ++it;
        } else {
            closeSocket(it->socket);  // never bound to a port, so portClose() has nothing to act on
            it = knownSockets.erase(it);
        }
    }
}

/**
 * Counts the accepted connections that still occupy a connection slot, for the maxConnections cap.
 *
 * An entry not yet bound to a port is a live socket and counts. A bound entry counts only while its port is open:
 * shutdownAllClients() closes bound ports but keeps their entries so the ports can still be released, and those
 * closed entries must not hold slots, or a server that is shut down and restarted would refuse every new client.
 * @return the number of connections counted against factoryOptions.maxConnections
 */
int TcpServerPortFactory::countOpenConnections() const {
    int count = 0;
    for (const auto& ks : knownSockets) {
        if (!ks.port || portIsOpened(ks.port)) count++;
    }
    return count;
}

/**
 * This is a private function, typically called by locatePorts() to process all pending connection requests.
 * @return
 */
bool TcpServerPortFactory::processPendingConnections(std::function<void(const socket_entry_t&)> cb) {
    struct sockaddr_in clientaddr;      // client addr
    char hostaddrp[INET6_ADDRSTRLEN];
    int clientfd = -1;                   // socket associated to the client
    socklen_t clientlen = sizeof(clientaddr); // byte size of client's address
    bool result = false;                // true if one or more connections are successfully accepted

    // No active listener (never started, or torn down after a setup failure).  Without this guard a
    // failed listener (listen_fd == 0) would accept(0) on every call, spamming the error log.
    if (listen_fd <= 0)
        return false;

    do {
        // accept: wait for a connection request
        clientfd = accept(listen_fd, (struct sockaddr *) &clientaddr, &clientlen);
        if (clientfd >= 0) {
            // Enforce the connection cap: refuse the connection by closing it at accept.
            if (countOpenConnections() >= factoryOptions.maxConnections) {
                closeSocket(clientfd);
                log_warn(IS_LOG_PORT_FACTORY, "tcpServerPortFactory rejected an incoming TCP connection: %d connections already open (maximum).", factoryOptions.maxConnections);
                continue;
            }

            // getnameinfo: determine who has connected
            if (getnameinfo((struct sockaddr *) &clientaddr, clientlen, hostaddrp, sizeof(hostaddrp), nullptr, 0, NI_NUMERICHOST) == 0) {
                std::string tcpPortName = utils::string_format("tcp://%s:%d", hostaddrp, ntohs(clientaddr.sin_port));

                auto out = knownSockets.emplace(clientfd, tcpPortName);
                cb(*out.first);
                result = out.second;
                log_info(IS_LOG_PORT_FACTORY, "tcpServerPortFactory accepted incoming TCP port %s", tcpPortName.c_str());
            } else {
#ifdef PLATFORM_IS_WINDOWS
                closesocket(clientfd);
#else
                close(clientfd);
#endif
                log_warn(IS_LOG_PORT_FACTORY, "tcpServerPortFactory unable to extract remote IP address from socket.");
            }
        } else {
#ifdef PLATFORM_IS_WINDOWS
            if (WSAGetLastError() != WSAEWOULDBLOCK) {
                log_error(IS_LOG_PORT_FACTORY, "tcpServerPortFactory::accept() reported an error while accepting incoming connections.");
                return false;
            }
#else
            if ((errno != EAGAIN) && (errno != EWOULDBLOCK)) {
                log_error(IS_LOG_PORT_FACTORY, "tcpServerPortFactory::accept() reported an error while accepting incoming connections.");
                return false;
            }
#endif
        }
    } while (clientfd >= 0);

    return result;
}
