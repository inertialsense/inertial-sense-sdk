/**
 * @file ISCborConfig.h
 * @brief A host-side model of the configuration a device serves over CBOR: what each domain holds, what differs from
 *        the firmware's defaults, edits waiting to be sent, and what became of the last send.
 *
 * ISCborConfig is the logic behind a configuration editor, without any user interface. It discovers the device on a
 * link and the devices behind it from CAPABILITIES, reads each domain's values and defaults, and sends staged edits as
 * one DATA message per device. Every request is asynchronous: the owner calls step() periodically, while the device
 * itself is stepped by whoever owns its port. Which fields exist is taken from the device's replies and the names,
 * types and descriptions from the registry metadata, so a key added to the registry needs no code here.
 *
 * Design: is-common/docs_internal/cbor/CBOR_PROTOCOL_DESIGN.md
 *
 * @author Kyle Mallory on 2026-12-22
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#ifndef IS_CBOR_CONFIG_H
#define IS_CBOR_CONFIG_H

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "ISCbor.h"
#include "cbor/cbor_registry_meta.h"

class ISDevice;

/** A configuration editor's model of one link: the device on it and the devices behind that one */
class ISCborConfig : public std::enable_shared_from_this<ISCborConfig>
{
public:
    static constexpr uint32_t REPLY_TIMEOUT_MS = 1000;      //!< time allowed for each reply
    static constexpr size_t TRAFFIC_MAX = 200;              //!< messages kept for the traffic view

    /** Where a leaf's default value came from */
    enum class DefaultSource
    {
        None,           //!< Not known: the firmware computes it and does not report it
        Registry,       //!< The registry's recorded default (firmware without GET_DEFAULTS)
        Device,         //!< The device's GET_DEFAULTS reply
    };

    /** What became of a leaf in the last send */
    enum class Outcome
    {
        None,           //!< Not part of the last send
        Pending,        //!< Sent, or waiting to be read back
        Ok,             //!< The device holds the value sent
        Adjusted,       //!< Accepted, and the device holds another value
        Rejected,       //!< Named in the reply's error keys, or the domain was rejected without naming any
        NotApplied,     //!< Not applied because another value in the domain was rejected
        Timeout,        //!< No reply
    };

    /** One field that is not a map */
    struct Leaf
    {
        std::vector<uint16_t>       keys;           //!< Key path within the domain
        std::string                 path;           //!< Names joined by '.', e.g. "Receiver.GNSS1.type"
        const cbor_field_t*         field = nullptr;    //!< Type and count
        const cbor_field_meta_t*    meta = nullptr;     //!< Description, units, value names, flags
        size_t                      offset = 0;     //!< Place in the domain's view struct
        bool                        present = false;    //!< The device reported it
        std::vector<uint8_t>        value;          //!< The device's value, as in the view struct
        std::vector<uint8_t>        defaultValue;   //!< Its default, if defaultSource says one is known
        DefaultSource               defaultSource = DefaultSource::None;
        std::vector<uint8_t>        staged;         //!< The edit waiting to be sent; empty if none
        std::vector<uint8_t>        sent;           //!< What the last send carried
        Outcome                     outcome = Outcome::None;

        /** @return true if the value is known to differ from the default */
        bool differs() const { return present && defaultSource != DefaultSource::None && value != defaultValue; }
    };

    /** One domain of one device */
    struct Domain
    {
        uint16_t                    key = 0;        //!< Root key
        std::string                 name;           //!< Registry name
        const cbor_domain_meta_t*   meta = nullptr; //!< Schema and metadata
        std::vector<Leaf>           leaves;         //!< Every key the registry defines; the device's are marked present
        std::vector<uint16_t>       served;         //!< Top-level keys CAPABILITIES lists
        bool                        loaded = false; //!< Values have been read
        uint8_t                     status = CBOR_MSG_STATUS_OK;    //!< Outcome of the last read or send
        bool                        timedOut = false;               //!< The last read or send got no reply
    };

    /** One device */
    struct Target
    {
        uint64_t                        devId = 0;              //!< Unique ID
        bool                            behind = false;         //!< Reached through the link's device
        bool                            defaultsSupported = true;   //!< Answers GET_DEFAULTS
        std::vector<Domain>             domains;                //!< Configuration and state domains, in key order
        std::map<uint16_t, std::string> lists;                  //!< RMC, RMC_STORED and ROUTE_FILTER as YAML
        std::vector<uint16_t>           listDomains;            //!< Which of those the device serves
    };

    /** One message sent or received */
    struct Traffic
    {
        uint32_t                timeMs = 0;     //!< Host time
        bool                    sent = false;   //!< Sent by the host, else received
        uint64_t                devId = 0;      //!< Replying or addressed device; 0 for the link's device
        std::vector<uint8_t>    msg;            //!< The message
    };

    /** Where the model is in its work */
    enum class Phase
    {
        Idle,           //!< Nothing loaded
        Loading,        //!< Reading capabilities, values and defaults
        Ready,          //!< Loaded, nothing in progress
        Sending,        //!< Waiting for the replies to a send
        ReadingBack,    //!< Reading what the device holds after a send
        Failed,         //!< The device did not answer, or does not serve CBOR
    };

    /**
     * @brief Creates the model of a device. It does nothing until load().
     * @param device  the device on the link; its owner keeps stepping it
     * @return the model
     */
    static std::shared_ptr<ISCborConfig> create(std::shared_ptr<ISDevice> device);

    ~ISCborConfig();
    ISCborConfig(const ISCborConfig&) = delete;
    ISCborConfig& operator=(const ISCborConfig&) = delete;

    void load();
    void step();
    size_t send();

    std::string stage(size_t target, size_t domain, size_t leaf, const std::string& text);
    bool stageDefault(size_t target, size_t domain, size_t leaf);
    void stageDomainDefaults(size_t target, size_t domain);
    void unstage(size_t target, size_t domain, size_t leaf);
    void unstageAll();

    void read(const std::function<void(const std::vector<Target>&)>& fn) const;
    std::deque<Traffic> traffic() const;

    /** @return true while a request is waiting or in flight */
    bool busy() const;
    /** @return the current phase */
    Phase phase() const { return phase_; }
    /** @return a counter that changes whenever anything a view shows has changed */
    uint32_t revision() const { return revision_; }
    /** @return the device the model is of */
    const std::shared_ptr<ISDevice>& device() const { return device_; }

    static std::string formatValue(const Leaf& leaf, const std::vector<uint8_t>& bytes);
    static std::string parseValue(const Leaf& leaf, const std::string& text, std::vector<uint8_t>& out);
    static std::string typeName(const Leaf& leaf);
    static bool editable(const Target& target, const Domain& domain, const Leaf& leaf, bool internalUser);

private:
    /** One request waiting to be made */
    struct Job
    {
        enum class Kind { Discover, DiscoverBehind, Values, Defaults, List, Write, ReadBack };

        Kind                        kind;
        size_t                      target = 0;     //!< Index into targets_
        uint16_t                    domain = 0;     //!< Root key, for a read
        std::vector<cbor_path_t>    paths;          //!< Fields to read; empty = every field
        std::vector<uint16_t>       domains;        //!< Root keys a Write carries
        int                         attempts = 0;
    };

    explicit ISCborConfig(std::shared_ptr<ISDevice> device) : device_(std::move(device)) {}

    bool buildRequest(const Job& job, CborRequest& req, bool& collectAll);
    void onReplies(const Job& job, const std::vector<CborReply>& replies);
    void onCapabilities(const Job& job, const std::vector<CborReply>& replies);
    void onRead(const Job& job, const std::vector<CborReply>& replies);
    void onWrite(const Job& job, const std::vector<CborReply>& replies);
    void addTarget(uint64_t devId, bool behind, const CborReply& reply);
    void verify(Domain& domain);
    void record(bool sent, uint64_t devId, const uint8_t* msg, size_t len);
    Domain* findDomain(size_t target, uint16_t key);
    Leaf* leafAt(size_t target, size_t domain, size_t leaf);
    void finishIfIdle();

    std::shared_ptr<ISDevice>   device_;
    mutable std::mutex          mutex_;             //!< Guards everything below
    std::vector<Target>         targets_;
    std::deque<Job>             queue_;
    std::deque<Traffic>         traffic_;
    bool                        inFlight_ = false;  //!< A request of this model is waiting for its replies
    uint32_t                    generation_ = 0;    //!< Changes on load(), so a late reply to an old request is dropped
    std::atomic<Phase>          phase_{ Phase::Idle };
    std::atomic<uint32_t>       revision_{ 0 };
};

#endif // IS_CBOR_CONFIG_H
