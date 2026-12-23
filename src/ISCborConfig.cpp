/**
 * @file ISCborConfig.cpp
 * @brief The configuration editor's model (ISCborConfig.h).
 *
 * Work is a queue of jobs, one CBOR request each, because a device runs one request at a time. A job's reply is handled
 * on the thread that steps the device, and may add jobs: narrowing a read that did not fit, or reading back what was
 * written. The model's mutex is never held while a request is started, since starting one takes the device's port lock
 * and a reply arrives with that lock held.
 *
 * @author Kyle Mallory on 2026-12-22
 * @copyright Copyright (c) 2026 Inertial Sense, Inc. All rights reserved.
 */

#include "ISCborConfig.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <yaml-cpp/yaml.h>

#include "ISCborFormat.h"
#include "ISDevice.h"
#include "ISUtilities.h"

namespace
{

constexpr int MAX_BUSY_ATTEMPTS = 5;          //!< retries of a read a device answers ERROR (busy)
constexpr size_t WRITE_BUFFER_SIZE = 4096;    //!< room to encode one domain's staged values

/**
 * @param key  a root domain key
 * @return true for the domains shown as lists rather than edited field by field
 */
bool isListDomain(uint16_t key)
{
    return key == CBOR_DOMAIN_RMC || key == CBOR_DOMAIN_RMC_STORED || key == CBOR_DOMAIN_ROUTE_FILTER;
}

/**
 * Appends a leaf for each non-map field of a schema, in key order, depth first.
 *
 * @param domain  [in,out] the domain being built
 * @param schema  the map's schema
 * @param parent  name-table index of the map, or CBOR_REGISTRY_NO_PARENT
 * @param base    offset of the map in the view struct
 * @param keys    key path of the map
 * @param path    names of the map, ending in '.' unless empty
 */
void addLeaves(ISCborConfig::Domain& domain, const cbor_schema_t& schema, int parent, size_t base, std::vector<uint16_t>& keys, const std::string& path)
{
    for (uint16_t i = 0; i < schema.count; i++)
    {
        const cbor_field_t& f = schema.fields[i];
        int index = cbor_registry_field_index(domain.key, parent, f.key);
        if (index < 0)
            continue;
        std::string name = path + cbor_registry_field_at(domain.key, index)->name;
        keys.push_back(f.key);
        if (f.type == CBOR_T_MAP)
        {
            addLeaves(domain, *f.sub, index, base + f.offset, keys, name + ".");
        }
        else
        {
            ISCborConfig::Leaf leaf;
            leaf.keys = keys;
            leaf.path = name;
            leaf.field = &f;
            leaf.meta = &domain.meta->fields[index];
            leaf.offset = base + f.offset;
            domain.leaves.push_back(std::move(leaf));
        }
        keys.pop_back();
    }
}

/**
 * @param keys  a key path no deeper than CBOR_PATH_MAX_DEPTH
 * @return it as a cbor_path_t
 */
cbor_path_t toPath(const std::vector<uint16_t>& keys)
{
    cbor_path_t p = {};
    p.depth = (uint8_t)std::min<size_t>(keys.size(), CBOR_PATH_MAX_DEPTH);
    for (uint8_t i = 0; i < p.depth; i++)
        p.key[i] = keys[i];
    return p;
}

/**
 * @param leaf  a leaf
 * @param path  a key path
 * @return true if the leaf is at path or under it
 */
bool under(const ISCborConfig::Leaf& leaf, const cbor_path_t& path)
{
    if (leaf.keys.size() < path.depth)
        return false;
    return std::equal(path.key, path.key + path.depth, leaf.keys.begin());
}

/** What one domain's reply carried */
struct Decoded
{
    std::vector<std::pair<size_t, std::vector<uint8_t>>> values;    //!< Leaf index and its bytes
    std::vector<cbor_path_t> tooLarge;                              //!< Maps and fields that did not fit
};

/**
 * Walks a domain's reply map.
 *
 * @param domain  the domain
 * @param it      decoder positioned at the map; advanced past it
 * @param schema  the map's schema
 * @param base    offset of the map in the view struct
 * @param keys    key path of the map
 * @param byOffset  leaf index of each view offset
 * @param out     [in,out] receives the values and the parts that did not fit
 * @return false if the reply is malformed
 */
bool decodeMap(const ISCborConfig::Domain& domain, nanocbor_value_t& it, const cbor_schema_t& schema, size_t base, std::vector<uint16_t>& keys, const std::map<size_t, size_t>& byOffset, Decoded& out)
{
    nanocbor_value_t map;
    if (nanocbor_enter_map(&it, &map) < 0)
        return false;
    while (!nanocbor_at_end(&map))
    {
        uint16_t key;
        int rc = cbor_msg_next_key(&map, &key);
        if (rc < 0)
            return false;
        if (rc > 0)
            continue;
        if (key == CBOR_MSG_STATUS && !keys.empty())
        {
            out.tooLarge.push_back(toPath(keys));
            if (nanocbor_skip(&map) < 0)
                return false;
            continue;
        }
        const cbor_field_t* f = cbor_codec_find_field(&schema, key);
        if (!f)
        {
            if (nanocbor_skip(&map) < 0)
                return false;
            continue;
        }
        keys.push_back(key);
        if (f->type == CBOR_T_MAP && nanocbor_get_type(&map) == NANOCBOR_TYPE_MAP)
        {
            if (!decodeMap(domain, map, *f->sub, base + f->offset, keys, byOffset, out))
                return false;
        }
        else
        {
            auto leaf = byOffset.find(base + f->offset);
            std::vector<uint8_t> bytes(cbor_codec_field_size(f), 0);
            nanocbor_value_t start = map;
            if (leaf != byOffset.end() && f->type != CBOR_T_MAP && cbor_codec_decode_value(&map, f, bytes.data(), nullptr, nullptr) == CBOR_CODEC_OK)
            {
                out.values.emplace_back(leaf->second, std::move(bytes));
            }
            else
            {
                map = start;
                if (nanocbor_skip(&map) < 0)
                    return false;
            }
        }
        keys.pop_back();
    }
    return nanocbor_leave_container(&it, &map) >= 0;
}

/**
 * Encodes the staged leaves of one map level as a CBOR map, leaving out maps with nothing staged.
 *
 * @param domain  the domain
 * @param schema  the map's schema
 * @param base    offset of the map in the view struct
 * @param enc     encoder to write to
 */
void encodeStaged(const ISCborConfig::Domain& domain, const cbor_schema_t& schema, size_t base, nanocbor_encoder_t* enc)
{
    // Leaves are matched by their offset in the view struct; a map holds the offsets from its own to the next field's
    auto staged = [&](const cbor_field_t& f)
    {
        size_t from = base + f.offset, to = from + cbor_codec_field_size(&f);
        return std::any_of(domain.leaves.begin(), domain.leaves.end(), [&](const ISCborConfig::Leaf& l) { return !l.staged.empty() && l.offset >= from && l.offset < to; });
    };
    size_t count = 0;
    for (uint16_t i = 0; i < schema.count; i++)
        if (staged(schema.fields[i]))
            count++;
    nanocbor_fmt_map(enc, count);
    for (uint16_t i = 0; i < schema.count; i++)
    {
        const cbor_field_t& f = schema.fields[i];
        if (!staged(f))
            continue;
        nanocbor_fmt_uint(enc, f.key);
        if (f.type == CBOR_T_MAP)
        {
            encodeStaged(domain, *f.sub, base + f.offset, enc);
            continue;
        }
        for (const auto& l : domain.leaves)
            if (l.offset == base + f.offset && !l.staged.empty())
                cbor_codec_encode_value(enc, &f, l.staged.data());
    }
}

/**
 * Reads one element of a numeric field, sign-extending a signed one.
 *
 * @param f  the field
 * @param p  the element, f.size bytes
 * @return the element
 */
int64_t elementInt(const cbor_field_t& f, const uint8_t* p)
{
    bool sign = f.type == CBOR_T_INT;
    switch (f.size)
    {
    case 1: return sign ? (int64_t)*(const int8_t*)p : (int64_t)*p;
    case 2:
    {
        uint16_t v;
        memcpy(&v, p, 2);
        return sign ? (int64_t)(int16_t)v : (int64_t)v;
    }
    case 4:
    {
        uint32_t v;
        memcpy(&v, p, 4);
        return sign ? (int64_t)(int32_t)v : (int64_t)v;
    }
    default:
    {
        uint64_t v;
        memcpy(&v, p, 8);
        return (int64_t)v;
    }
    }
}

/**
 * @param names  a value set, or nullptr
 * @param value  a value
 * @return the value as text, by name where one is known
 */
std::string namedValue(const cbor_meta_values_t* names, int64_t value)
{
    if (names && !names->bits)
    {
        for (uint16_t i = 0; i < names->count; i++)
            if (names->values[i].value == value)
                return names->values[i].name;
    }
    if (names && names->bits && value != 0)
    {
        std::string out;
        uint64_t left = (uint64_t)value;
        for (uint16_t i = 0; i < names->count; i++)
        {
            uint64_t group = (uint32_t)names->values[i].value;
            if (group && ((uint64_t)value & group) == group)
            {
                out += (out.empty() ? "" : "|") + std::string(names->values[i].name);
                left &= ~group;
            }
        }
        if (left == 0)
            return out;
        char hex[24];
        snprintf(hex, sizeof(hex), "0x%llX", (unsigned long long)value);
        return hex;
    }
    return std::to_string(value);
}

/**
 * Removes leading and trailing spaces and tabs.
 *
 * @param s  the text
 * @return s without them
 */
std::string trim(const std::string& s)
{
    size_t a = s.find_first_not_of(" \t"), b = s.find_last_not_of(" \t");
    return a == std::string::npos ? std::string() : s.substr(a, b - a + 1);
}

/**
 * Splits a text at a separator, trimming each part.
 *
 * @param s    the text
 * @param sep  the separator
 * @return the parts, at least one
 */
std::vector<std::string> split(const std::string& s, char sep)
{
    std::vector<std::string> out;
    size_t at = 0;
    while (true)
    {
        size_t next = s.find(sep, at);
        out.push_back(trim(s.substr(at, next == std::string::npos ? std::string::npos : next - at)));
        if (next == std::string::npos)
            return out;
        at = next + 1;
    }
}

/**
 * Parses an integer, in decimal or 0x hex.
 *
 * @param s    the text
 * @param out  [out] the value
 * @return false if s is not wholly a number
 */
bool parseInt(const std::string& s, long long& out)
{
    if (s.empty())
        return false;
    char* end = nullptr;
    errno = 0;
    int base = (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) ? 16 : 10;
    out = strtoll(s.c_str(), &end, base);
    return errno == 0 && *end == '\0';
}

/**
 * Parses one element of a numeric or boolean field into p.
 *
 * @param f      the field
 * @param names  its value names, or nullptr
 * @param text   the element's text
 * @param p      [out] the element, f.size bytes
 * @return empty on success, else what was wrong
 */
std::string parseElement(const cbor_field_t& f, const cbor_meta_values_t* names, const std::string& text, uint8_t* p)
{
    if (f.type == CBOR_T_BOOL)
    {
        if (text != "true" && text != "false" && text != "0" && text != "1")
            return "enter true or false";
        *p = (text == "true" || text == "1") ? 1 : 0;
        return "";
    }
    if (f.type == CBOR_T_FLOAT)
    {
        char* end = nullptr;
        double v = strtod(text.c_str(), &end);
        if (text.empty() || *end != '\0')
            return "enter a number";
        if (f.size == 4)
        {
            float single = (float)v;
            memcpy(p, &single, 4);
        }
        else
            memcpy(p, &v, 8);
        return "";
    }
    long long v = 0;
    bool have = parseInt(text, v);
    if (!have && names)
    {
        v = 0;
        for (const std::string& part : names->bits ? split(text, '|') : std::vector<std::string>{ text })
        {
            long long one = 0;
            bool found = parseInt(part, one);
            for (uint16_t i = 0; !found && i < names->count; i++)
                if (part == names->values[i].name)
                {
                    one = (uint32_t)names->values[i].value;
                    found = true;
                }
            if (!found)
                return "unknown value '" + part + "'";
            v |= one;
        }
        have = true;
    }
    if (!have)
        return "enter an integer";
    bool sign = f.type == CBOR_T_INT;
    if (f.size < 8)
    {
        long long max = (1LL << (f.size * 8 - (sign ? 1 : 0))) - 1;
        long long min = sign ? -max - 1 : 0;
        if (v < min || v > max)
            return "out of range (" + std::to_string(min) + " to " + std::to_string(max) + ")";
    }
    else if (!sign && v < 0)
        return "out of range";
    memcpy(p, &v, f.size);    // little-endian, as every host the SDK builds for
    return "";
}

}    // namespace

/**
 * Creates the model of a device. It does nothing until load().
 *
 * @param device  the device on the link; its owner keeps stepping it
 * @return the model
 */
std::shared_ptr<ISCborConfig> ISCborConfig::create(std::shared_ptr<ISDevice> device)
{
    return std::shared_ptr<ISCborConfig>(new ISCborConfig(std::move(device)));
}

/**
 * Stops observing the device's sent messages. A request still in flight finishes into nothing, since its completion
 * holds only a weak reference.
 */
ISCborConfig::~ISCborConfig()
{
    if (device_)
        device_->cborOnSent = nullptr;
}

/**
 * Discards everything, staged edits included, and reads the device and those behind it again.
 */
void ISCborConfig::load()
{
    std::lock_guard<std::mutex> lock(mutex_);
    generation_++;
    inFlight_ = false;
    targets_.clear();
    queue_.clear();
    queue_.push_back({ Job::Kind::Discover });
    phase_ = Phase::Loading;
    revision_++;
}

/**
 * Starts the next waiting request when none of this model's is in flight. Call it periodically; a request that cannot
 * start because the device is running another is tried again on the next call.
 */
void ISCborConfig::step()
{
    Job job;
    CborRequest req;
    bool collectAll = false;
    uint32_t generation;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (inFlight_ || queue_.empty() || !device_)
            return;
        job = queue_.front();
        queue_.pop_front();
        if (!buildRequest(job, req, collectAll))
        {
            finishIfIdle();
            return;
        }
        inFlight_ = true;
        generation = generation_;
    }

    std::weak_ptr<ISCborConfig> weak = weak_from_this();
    if (!device_->cborOnSent)
        device_->cborOnSent = [weak](const uint8_t* msg, size_t len)
        {
            if (auto self = weak.lock())
            {
                std::lock_guard<std::mutex> lock(self->mutex_);
                self->record(true, 0, msg, len);
            }
        };

    bool started = device_->cborRequestAsync(
        req,
        [weak, job, generation](const std::vector<CborReply>& replies)
        {
            auto self = weak.lock();
            if (!self)
                return;
            std::lock_guard<std::mutex> lock(self->mutex_);
            if (generation != self->generation_)
                return;
            self->inFlight_ = false;
            self->onReplies(job, replies);
            self->finishIfIdle();
            self->revision_++;
        },
        REPLY_TIMEOUT_MS, collectAll);

    if (!started)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (generation != generation_)
            return;
        inFlight_ = false;
        if (device_->isConnected())
        {
            queue_.push_front(job);
        }
        else
        {
            queue_.clear();
            phase_ = Phase::Failed;
            revision_++;
        }
    }
}

/** Sets the phase once no work remains. The caller holds mutex_. */
void ISCborConfig::finishIfIdle()
{
    if (inFlight_ || !queue_.empty() || phase_ == Phase::Failed || phase_ == Phase::Idle)
        return;
    phase_ = Phase::Ready;
    revision_++;
}

/**
 * Builds the request a job makes. The caller holds mutex_.
 *
 * @param job         the job
 * @param req         [out] the request
 * @param collectAll  [out] true if several devices may answer
 * @return false if the job has nothing to ask
 */
bool ISCborConfig::buildRequest(const Job& job, CborRequest& req, bool& collectAll)
{
    collectAll = false;
    if (job.kind == Job::Kind::Discover)
    {
        req = CborRequest(CBOR_MSG_TYPE_GET);
        req.get(CBOR_DOMAIN_CAPABILITIES);
        return true;
    }
    if (job.kind == Job::Kind::DiscoverBehind)
    {
        uint64_t anyGpx = 0;
        cborDevFilterFromString("GPX", anyGpx);
        req = CborRequest(CBOR_MSG_TYPE_GET);
        req.to(anyGpx).get(CBOR_DOMAIN_CAPABILITIES);
        collectAll = true;
        return true;
    }

    if (job.target >= targets_.size())
        return false;
    Target& t = targets_[job.target];
    if (job.kind == Job::Kind::Defaults && !t.defaultsSupported)
        return false;

    if (job.kind == Job::Kind::Write)
    {
        req = CborRequest(CBOR_MSG_TYPE_DATA);
        req.ack(CBOR_ACK_TYPE_ACK_DETAILED);
        for (uint16_t key : job.domains)
        {
            Domain* d = findDomain(job.target, key);
            if (!d)
                continue;
            std::vector<uint8_t> buf(WRITE_BUFFER_SIZE);
            nanocbor_encoder_t enc;
            nanocbor_encoder_init(&enc, buf.data(), buf.size());
            encodeStaged(*d, *d->meta->schema, 0, &enc);
            buf.resize(nanocbor_encoded_len(&enc));
            req.value(key, std::move(buf));
        }
    }
    else
    {
        req = CborRequest(job.kind == Job::Kind::Defaults ? CBOR_MSG_TYPE_GET_DEFAULTS : CBOR_MSG_TYPE_GET);
        req.get(job.domain, job.paths);
    }
    if (t.behind)
        req.to(t.devId);
    return true;
}

/**
 * Handles a finished request. The caller holds mutex_.
 *
 * @param job      what was asked
 * @param replies  the replies; empty on a timeout
 */
void ISCborConfig::onReplies(const Job& job, const std::vector<CborReply>& replies)
{
    for (const CborReply& r : replies)
        record(false, r.env.srcDevId, r.msg.data(), r.msg.size());
    switch (job.kind)
    {
    case Job::Kind::Discover:
    case Job::Kind::DiscoverBehind: onCapabilities(job, replies); break;
    case Job::Kind::Write: onWrite(job, replies); break;
    default: onRead(job, replies); break;
    }
}

/**
 * Adds a device and queues the reads of everything its CAPABILITIES lists. The caller holds mutex_.
 *
 * @param devId   the device
 * @param behind  true if it is reached through the link's device
 * @param reply   its CAPABILITIES reply
 */
void ISCborConfig::addTarget(uint64_t devId, bool behind, const CborReply& reply)
{
    for (const Target& t : targets_)
        if (t.devId == devId)
            return;

    nanocbor_value_t it, map;
    if (!reply.find(CBOR_DOMAIN_CAPABILITIES, it) || nanocbor_enter_map(&it, &map) < 0)
        return;

    Target target;
    target.devId = devId;
    target.behind = behind;
    while (!nanocbor_at_end(&map))
    {
        uint16_t key;
        int rc = cbor_msg_next_key(&map, &key);
        if (rc < 0)
            return;
        if (rc > 0)
            continue;
        std::vector<uint16_t> served;
        nanocbor_value_t list;
        if (nanocbor_get_type(&map) == NANOCBOR_TYPE_ARR && nanocbor_enter_array(&map, &list) >= 0)
        {
            uint32_t k;
            while (!nanocbor_at_end(&list) && nanocbor_get_uint32(&list, &k) >= 0)
                served.push_back((uint16_t)k);
            if (nanocbor_leave_container(&map, &list) < 0)
                return;
        }
        else if (nanocbor_skip(&map) < 0)
            return;

        if (isListDomain(key))
        {
            target.listDomains.push_back(key);
            continue;
        }
        const cbor_domain_meta_t* meta = cbor_registry_domain_meta(key);
        if (!meta)
            continue;
        Domain d;
        d.key = key;
        d.name = cbor_registry_did_name(key);
        d.meta = meta;
        d.served = std::move(served);
        std::vector<uint16_t> keys;
        addLeaves(d, *meta->schema, CBOR_REGISTRY_NO_PARENT, 0, keys, "");
        target.domains.push_back(std::move(d));
    }
    std::sort(target.domains.begin(), target.domains.end(), [](const Domain& a, const Domain& b) { return a.key < b.key; });

    size_t index = targets_.size();
    for (const Domain& d : target.domains)
    {
        queue_.push_back({ Job::Kind::Values, index, d.key });
        queue_.push_back({ Job::Kind::Defaults, index, d.key });
    }
    for (uint16_t key : target.listDomains)
        queue_.push_back({ Job::Kind::List, index, key });
    targets_.push_back(std::move(target));
}

/**
 * Handles the answers to discovery. The link's device is found first; unless it is a GPX, the devices behind it are
 * then asked for. The caller holds mutex_.
 *
 * @param job      the discovery job
 * @param replies  the replies
 */
void ISCborConfig::onCapabilities(const Job& job, const std::vector<CborReply>& replies)
{
    if (job.kind == Job::Kind::Discover)
    {
        if (replies.empty())
        {
            queue_.clear();
            phase_ = Phase::Failed;
            return;
        }
        addTarget(replies[0].env.srcDevId, false, replies[0]);
        if ((replies[0].env.srcDevId >> 58) != IS_HARDWARE_TYPE_GPX)
            queue_.push_front({ Job::Kind::DiscoverBehind });
        return;
    }
    for (const CborReply& r : replies)
        addTarget(r.env.srcDevId, true, r);
}

/**
 * Handles the reply to a read of values, defaults or a list, queuing further reads for what did not fit. The caller
 * holds mutex_.
 *
 * @param job      the read
 * @param replies  the replies
 */
void ISCborConfig::onRead(const Job& job, const std::vector<CborReply>& replies)
{
    if (job.target >= targets_.size())
        return;
    Target& t = targets_[job.target];
    Domain* d = findDomain(job.target, job.domain);

    if (replies.empty())
    {
        if (d && job.kind != Job::Kind::Defaults)
        {
            d->timedOut = true;
            if (job.kind == Job::Kind::ReadBack)
                verify(*d);
        }
        return;
    }
    const CborReply& rep = replies.front();

    if (job.kind == Job::Kind::Defaults && rep.env.status == CBOR_MSG_STATUS_UNSUPPORTED)
    {    // firmware without GET_DEFAULTS: the registry's fixed defaults are what is known
        t.defaultsSupported = false;
        for (Domain& each : t.domains)
            for (Leaf& l : each.leaves)
                if (l.meta->flags & CBOR_FIELD_FIXED_DEFAULT)
                {
                    const uint8_t* p = (const uint8_t*)each.meta->defaults + l.offset;
                    l.defaultValue.assign(p, p + cbor_codec_field_size(l.field));
                    l.defaultSource = DefaultSource::Registry;
                }
        return;
    }

    if (job.kind == Job::Kind::List)
    {
        const char* name = cbor_registry_did_name(job.domain);
        YAML::Node all = cborToYaml(rep.msg.data(), rep.msg.size());
        if (name && all.IsMap() && all[name])
        {
            YAML::Emitter out;
            out << all[name];
            t.lists[job.domain] = out.c_str();
        }
        return;
    }
    if (!d)
        return;

    uint8_t status = rep.env.status != CBOR_MSG_STATUS_OK ? rep.env.status : rep.status(job.domain);
    if (status == CBOR_MSG_STATUS_ERROR && job.attempts < MAX_BUSY_ATTEMPTS)
    {
        Job again = job;
        again.attempts++;
        queue_.push_back(again);
        return;
    }
    if (status == CBOR_MSG_STATUS_RESP_TOO_LARGE)
    {    // the whole domain did not fit: ask for half of what was asked for at a time
        std::vector<cbor_path_t> paths = job.paths;
        if (paths.empty())
            for (uint16_t k : d->served)
                paths.push_back(toPath({ k }));
        if (paths.size() > 1)
        {
            Job low = job, high = job;
            low.paths.assign(paths.begin(), paths.begin() + paths.size() / 2);
            high.paths.assign(paths.begin() + paths.size() / 2, paths.end());
            queue_.push_front(high);
            queue_.push_front(low);
        }
        else
            d->status = status;
        return;
    }
    if (job.kind != Job::Kind::Defaults)
    {
        d->timedOut = false;
        d->status = status;
    }
    nanocbor_value_t it;
    if (status != CBOR_MSG_STATUS_OK || !rep.find(job.domain, it))
    {
        if (job.kind == Job::Kind::ReadBack)
        {    // the device cannot say what it holds, so no outcome is known
            d->timedOut = true;
            verify(*d);
        }
        return;
    }

    std::map<size_t, size_t> byOffset;
    for (size_t i = 0; i < d->leaves.size(); i++)
        byOffset[d->leaves[i].offset] = i;
    Decoded decoded;
    std::vector<uint16_t> keys;
    if (!decodeMap(*d, it, *d->meta->schema, 0, keys, byOffset, decoded))
        return;

    for (auto& v : decoded.values)
    {
        Leaf& l = d->leaves[v.first];
        if (job.kind == Job::Kind::Defaults)
        {
            l.defaultValue = std::move(v.second);
            l.defaultSource = DefaultSource::Device;
        }
        else
        {
            l.present = true;
            l.value = std::move(v.second);
        }
    }

    // A part that did not fit is asked for again, unless the request was for it alone and nothing came back
    std::vector<cbor_path_t> again;
    for (const cbor_path_t& p : decoded.tooLarge)
        if (!(job.paths.size() == 1 && job.paths[0].depth == p.depth && decoded.values.empty()))
            again.push_back(p);
    if (!again.empty())
    {
        Job next = job;
        next.paths = std::move(again);
        queue_.push_front(next);
        return;
    }
    if (job.kind == Job::Kind::Values)
        d->loaded = true;
    if (job.kind == Job::Kind::ReadBack)
        verify(*d);
}

/**
 * Settles the outcome of each leaf written once the domain has been read back.
 *
 * @param domain  the domain
 */
void ISCborConfig::verify(Domain& domain)
{
    for (Leaf& l : domain.leaves)
    {
        if (l.outcome != Outcome::Pending)
            continue;
        if (domain.timedOut)
        {
            l.outcome = Outcome::Timeout;
            continue;
        }
        l.outcome = (l.value == l.sent) ? Outcome::Ok : Outcome::Adjusted;
        l.staged.clear();
    }
}

/**
 * Handles the reply to a send: a rejected domain keeps its edits staged with the offending keys marked, and an accepted
 * one is read back. The caller holds mutex_.
 *
 * @param job      the send
 * @param replies  the replies
 */
void ISCborConfig::onWrite(const Job& job, const std::vector<CborReply>& replies)
{
    for (uint16_t key : job.domains)
    {
        Domain* d = findDomain(job.target, key);
        if (!d)
            continue;
        if (replies.empty())
        {
            d->timedOut = true;
            for (Leaf& l : d->leaves)
                if (l.outcome == Outcome::Pending)
                    l.outcome = Outcome::Timeout;
            continue;
        }
        const CborReply& rep = replies.front();
        uint8_t status = rep.env.status != CBOR_MSG_STATUS_OK ? rep.env.status : rep.status(key);
        d->timedOut = false;
        d->status = status;
        if (status != CBOR_MSG_STATUS_OK && status != CBOR_MSG_STATUS_RESP_TOO_LARGE)
        {
            std::vector<cbor_path_t> bad = rep.errKeys(key);
            for (Leaf& l : d->leaves)
            {
                if (l.outcome != Outcome::Pending)
                    continue;
                bool named = bad.empty() || std::any_of(bad.begin(), bad.end(), [&](const cbor_path_t& p) { return under(l, p); });
                l.outcome = named ? Outcome::Rejected : Outcome::NotApplied;
            }
            continue;
        }
        d->status = CBOR_MSG_STATUS_OK;
        queue_.push_back({ Job::Kind::ReadBack, job.target, key });
        phase_ = Phase::ReadingBack;
    }
}

/**
 * Sends every staged edit, one DATA message per device. A device's message that would not fit one packet is sent as one
 * message per domain.
 *
 * @return number of fields sent; 0 when nothing is staged or the model is still working
 */
size_t ISCborConfig::send()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (phase_ != Phase::Ready)
        return 0;
    size_t fields = 0;
    for (size_t i = 0; i < targets_.size(); i++)
    {
        Job job{ Job::Kind::Write, i };
        size_t bytes = 0;
        for (Domain& d : targets_[i].domains)
        {
            bool any = false;
            for (Leaf& l : d.leaves)
            {
                l.outcome = l.staged.empty() ? Outcome::None : Outcome::Pending;
                if (l.staged.empty())
                    continue;
                l.sent = l.staged;
                any = true;
                fields++;
            }
            if (!any)
                continue;
            std::vector<uint8_t> buf(WRITE_BUFFER_SIZE);
            nanocbor_encoder_t enc;
            nanocbor_encoder_init(&enc, buf.data(), buf.size());
            encodeStaged(d, *d.meta->schema, 0, &enc);
            bytes += nanocbor_encoded_len(&enc);
            job.domains.push_back(d.key);
        }
        if (job.domains.empty())
            continue;
        constexpr size_t ENVELOPE_ROOM = 64;    // the envelope keys and the root map
        if (bytes + ENVELOPE_ROOM <= ISB_MAX_DATASET_SIZE)
        {
            queue_.push_back(job);
            continue;
        }
        for (uint16_t key : job.domains)
        {
            Job one{ Job::Kind::Write, i };
            one.domains = { key };
            queue_.push_back(one);
        }
    }
    if (fields)
    {
        phase_ = Phase::Sending;
        revision_++;
    }
    return fields;
}

/**
 * Encodes the messages send() would send for the edits staged now, without sending them. Their MSG_REQ_ID is 0.
 *
 * @return one DATA message per device with a staged edit
 */
std::vector<std::vector<uint8_t>> ISCborConfig::preview()
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::vector<uint8_t>> out;
    for (size_t i = 0; i < targets_.size(); i++)
    {
        Job job{ Job::Kind::Write, i };
        for (const Domain& d : targets_[i].domains)
            if (std::any_of(d.leaves.begin(), d.leaves.end(), [](const Leaf& l) { return !l.staged.empty(); }))
                job.domains.push_back(d.key);
        CborRequest req;
        bool collectAll;
        if (!job.domains.empty() && buildRequest(job, req, collectAll))
            out.push_back(req.encode(0));
    }
    return out;
}

/**
 * @param target  index of a device
 * @param key     root domain key
 * @return that device's domain, or nullptr. The caller holds mutex_.
 */
ISCborConfig::Domain* ISCborConfig::findDomain(size_t target, uint16_t key)
{
    if (target >= targets_.size())
        return nullptr;
    for (Domain& d : targets_[target].domains)
        if (d.key == key)
            return &d;
    return nullptr;
}

/**
 * @param target  index of a device
 * @param domain  index of a domain of it
 * @param leaf    index of a leaf of it
 * @return the leaf, or nullptr for an index out of range. The caller holds mutex_.
 */
ISCborConfig::Leaf* ISCborConfig::leafAt(size_t target, size_t domain, size_t leaf)
{
    if (target >= targets_.size() || domain >= targets_[target].domains.size() || leaf >= targets_[target].domains[domain].leaves.size())
        return nullptr;
    return &targets_[target].domains[domain].leaves[leaf];
}

/**
 * Stages a new value for a leaf. Staging the value the device already holds removes the edit.
 *
 * @param target  index of the device
 * @param domain  index of the domain
 * @param leaf    index of the leaf
 * @param text    the value, as formatValue() writes it
 * @return empty on success, else what was wrong
 */
std::string ISCborConfig::stage(size_t target, size_t domain, size_t leaf, const std::string& text)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Leaf* l = leafAt(target, domain, leaf);
    if (!l || !l->present)
        return "the device does not have this field";
    std::vector<uint8_t> bytes;
    std::string error = parseValue(*l, text, bytes);
    if (!error.empty())
        return error;
    if (bytes == l->value)
        l->staged.clear();
    else
        l->staged = std::move(bytes);
    l->outcome = Outcome::None;
    revision_++;
    return "";
}

/**
 * Stages a leaf's default.
 *
 * @param target  index of the device
 * @param domain  index of the domain
 * @param leaf    index of the leaf
 * @return false if the default is not known
 */
bool ISCborConfig::stageDefault(size_t target, size_t domain, size_t leaf)
{
    std::lock_guard<std::mutex> lock(mutex_);
    Leaf* l = leafAt(target, domain, leaf);
    if (!l || !l->present || l->defaultSource == DefaultSource::None)
        return false;
    if (l->defaultValue == l->value)
        l->staged.clear();
    else
        l->staged = l->defaultValue;
    l->outcome = Outcome::None;
    revision_++;
    return true;
}

/**
 * Stages the default of every field of a domain that differs from it, leaving out the fields of a GPX that its IMX
 * controls.
 *
 * @param target  index of the device
 * @param domain  index of the domain
 */
void ISCborConfig::stageDomainDefaults(size_t target, size_t domain)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (target >= targets_.size() || domain >= targets_[target].domains.size())
        return;
    const Target& t = targets_[target];
    Domain& d = targets_[target].domains[domain];
    for (Leaf& l : d.leaves)
        if (l.differs() && editable(t, d, l, true))
            l.staged = l.defaultValue;
    revision_++;
}

/**
 * Clears a domain's last send status once none of its edits remain, since it described those edits.
 *
 * @param d  the domain
 */
static void clearStatusWhenUnedited(ISCborConfig::Domain& d)
{
    if (std::none_of(d.leaves.begin(), d.leaves.end(), [](const ISCborConfig::Leaf& l) { return !l.staged.empty(); }))
        d.status = CBOR_MSG_STATUS_OK;
}

/**
 * Removes a leaf's staged edit.
 *
 * @param target  index of the device
 * @param domain  index of the domain
 * @param leaf    index of the leaf
 */
void ISCborConfig::unstage(size_t target, size_t domain, size_t leaf)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (Leaf* l = leafAt(target, domain, leaf))
    {
        l->staged.clear();
        l->outcome = Outcome::None;
        clearStatusWhenUnedited(targets_[target].domains[domain]);
        revision_++;
    }
}

/** Removes every staged edit. */
void ISCborConfig::unstageAll()
{
    std::lock_guard<std::mutex> lock(mutex_);
    for (Target& t : targets_)
        for (Domain& d : t.domains)
        {
            for (Leaf& l : d.leaves)
            {
                l.staged.clear();
                l.outcome = Outcome::None;
            }
            d.status = CBOR_MSG_STATUS_OK;
        }
    revision_++;
}

/**
 * Gives fn the devices and their domains, holding the model still while it runs. fn must not call the model.
 *
 * @param fn  called with the devices
 */
void ISCborConfig::read(const std::function<void(const std::vector<Target>&)>& fn) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    fn(targets_);
}

/**
 * Copies the message log.
 *
 * @return the most recent messages sent and received, oldest first
 */
std::deque<ISCborConfig::Traffic> ISCborConfig::traffic() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return traffic_;
}

/**
 * Reports whether the model has work outstanding.
 *
 * @return true while a request is waiting or in flight
 */
bool ISCborConfig::busy() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return inFlight_ || !queue_.empty();
}

/**
 * Adds a message to the traffic log, dropping the oldest beyond TRAFFIC_MAX. The caller holds mutex_.
 *
 * @param sent   true if the host sent it
 * @param devId  the replying device
 * @param msg    the message
 * @param len    its length
 */
void ISCborConfig::record(bool sent, uint64_t devId, const uint8_t* msg, size_t len)
{
    traffic_.push_back({ current_timeMs(), sent, devId, std::vector<uint8_t>(msg, msg + len) });
    while (traffic_.size() > TRAFFIC_MAX)
        traffic_.pop_front();
    revision_++;
}

/**
 * Formats a value of a leaf as text: value names where the registry has them, arrays as comma-separated elements, byte
 * strings as hex.
 *
 * @param leaf   the leaf
 * @param bytes  the value, as in the view struct
 * @return the text; empty if bytes does not hold a whole value
 */
std::string ISCborConfig::formatValue(const Leaf& leaf, const std::vector<uint8_t>& bytes)
{
    const cbor_field_t& f = *leaf.field;
    if (bytes.size() < cbor_codec_field_size(&f))
        return "";
    if (f.type == CBOR_T_TEXT)
        return std::string((const char*)bytes.data(), strnlen((const char*)bytes.data(), f.count));
    if (f.type == CBOR_T_BYTES)
    {
        std::string out;
        char hex[3];
        for (uint16_t i = 0; i < f.count; i++)
        {
            snprintf(hex, sizeof(hex), "%02X", bytes[i]);
            out += hex;
        }
        return out;
    }
    std::string out;
    for (uint16_t i = 0; i < (f.count ? f.count : 1); i++)
    {
        const uint8_t* p = bytes.data() + (size_t)i * f.size;
        if (i)
            out += ", ";
        if (f.type == CBOR_T_BOOL)
            out += *p ? "true" : "false";
        else if (f.type == CBOR_T_FLOAT)
        {
            char text[32];
            if (f.size == 4)
            {
                float v;
                memcpy(&v, p, 4);
                snprintf(text, sizeof(text), "%.7g", (double)v);
            }
            else
            {
                double v;
                memcpy(&v, p, 8);
                snprintf(text, sizeof(text), "%.12g", v);
            }
            out += text;
        }
        else
            out += namedValue(leaf.meta ? leaf.meta->values : nullptr, elementInt(f, p));
    }
    return out;
}

/**
 * Parses text into a leaf's value, checking it against the field's type, range and value names.
 *
 * @param leaf  the leaf
 * @param text  the text, as formatValue() writes it; an integer may also be given in hex
 * @param out   [out] the value, as in the view struct
 * @return empty on success, else what was wrong
 */
std::string ISCborConfig::parseValue(const Leaf& leaf, const std::string& text, std::vector<uint8_t>& out)
{
    const cbor_field_t& f = *leaf.field;
    out.assign(cbor_codec_field_size(&f), 0);
    if (f.type == CBOR_T_TEXT)
    {
        if (text.size() >= f.count)
            return "at most " + std::to_string(f.count - 1) + " characters";
        memcpy(out.data(), text.data(), text.size());
        return "";
    }
    if (f.type == CBOR_T_BYTES)
    {
        std::string hex = trim(text);
        if (hex.size() != (size_t)f.count * 2 || hex.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
            return "enter " + std::to_string(f.count * 2) + " hex digits";
        for (uint16_t i = 0; i < f.count; i++)
            out[i] = (uint8_t)strtoul(hex.substr(i * 2, 2).c_str(), nullptr, 16);
        return "";
    }
    const cbor_meta_values_t* names = leaf.meta ? leaf.meta->values : nullptr;
    std::vector<std::string> parts = f.count ? split(text, ',') : std::vector<std::string>{ trim(text) };
    if (f.count && parts.size() != f.count)
        return "enter " + std::to_string(f.count) + " values separated by commas";
    for (size_t i = 0; i < parts.size(); i++)
    {
        std::string error = parseElement(f, names, parts[i], out.data() + i * f.size);
        if (!error.empty())
            return error;
    }
    return "";
}

/**
 * @param leaf  a leaf
 * @return its type as a user reads it, e.g. "float32[3]" or "uint16 bits"
 */
std::string ISCborConfig::typeName(const Leaf& leaf)
{
    const cbor_field_t& f = *leaf.field;
    std::string t;
    switch (f.type)
    {
    case CBOR_T_UINT: t = "uint" + std::to_string(f.size * 8); break;
    case CBOR_T_INT: t = "int" + std::to_string(f.size * 8); break;
    case CBOR_T_FLOAT: t = "float" + std::to_string(f.size * 8); break;
    case CBOR_T_BOOL: t = "bool"; break;
    case CBOR_T_TEXT: return "text[" + std::to_string(f.count) + "]";
    case CBOR_T_BYTES: return "bytes[" + std::to_string(f.count) + "]";
    default: t = "map"; break;
    }
    if (leaf.meta && leaf.meta->values)
        t = leaf.meta->values->name;
    if (f.count)
        t += "[" + std::to_string(f.count) + "]";
    return t;
}

/**
 * Whether a user may edit a leaf: the device reports it, its IMX does not control it, and it is not restricted or the
 * user is an internal one.
 *
 * @param target        the device
 * @param domain        the domain
 * @param leaf          the leaf
 * @param internalUser  true for a user who may edit restricted keys
 * @return true if it may be edited
 */
bool ISCborConfig::editable(const Target& target, const Domain& domain, const Leaf& leaf, bool internalUser)
{
    if (!leaf.present || (target.behind && (leaf.meta->flags & CBOR_FIELD_IMX_CONTROLS_GPX)))
        return false;
    return internalUser || !((domain.meta->flags | leaf.meta->flags) & CBOR_FIELD_RESTRICTED);
}
