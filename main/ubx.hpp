#pragma once

#include <vector>
#include <numeric>
#include <algorithm>
#include <span>
#include <cstdint>
#include <iterator>
#include <array>
#include <cstddef>

namespace mengyu::periph::gnss::ubx
{
constexpr size_t ubx_max_message_length = 512;
struct ubx_message_view
{
    uint8_t msg_class;
    uint8_t msg_id;
    std::span<const std::byte> payload;
};
inline bool validate_checksum(std::span<const std::byte> frame)
{
    if (frame.size() < 8)
        return false;
    if (frame[0] != std::byte{0xB5} || frame[1] != std::byte{0x62})
        return false;
    const uint16_t payload_length = static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8);
    if (frame.size() != static_cast<size_t>(payload_length) + 8)
        return false;
    std::span<const std::byte> part_to_checksum(frame.begin() + 2, frame.begin() + 6 + payload_length);
    uint8_t ck_a = 0, ck_b = 0;
    for (const auto& byte : part_to_checksum)
    {
        ck_a += static_cast<uint8_t>(byte);
        ck_b += ck_a;
    }
    const uint8_t actual_ck_a = static_cast<uint8_t>(frame[frame.size() - 2]);
    const uint8_t actual_ck_b = static_cast<uint8_t>(frame[frame.size() - 1]);
    return actual_ck_a == ck_a && actual_ck_b == ck_b;
}

class ubx_parser;
class ubx_iterator
{
public:
    using iterator_category = std::input_iterator_tag;
    using value_type = ubx_message_view;
    using difference_type = std::ptrdiff_t;
    using pointer = const value_type*;
    using reference = const value_type&;

    ubx_iterator() = default;
    explicit ubx_iterator(ubx_parser& parser);

    reference operator*() const { return _current_message; }
    pointer operator->() const { return &_current_message; }

    ubx_iterator& operator++()
    {
        find_next_message();
        return *this;
    }
    ubx_iterator operator++(int)
    {
        ubx_iterator tmp = *this;
        ++*this;
        return tmp;
    }

    friend bool operator==(const ubx_iterator& a, const ubx_iterator& b)
    {
        if (a._is_end && b._is_end)
            return true;
        return a._parser == b._parser && a._is_end == b._is_end;
    }

    friend bool operator!=(const ubx_iterator& a, const ubx_iterator& b) { return !(a == b); }

private:
    void find_next_message();
    void parse_message(std::span<const std::byte> frame);

    ubx_parser* _parser{nullptr};
    ubx_message_view _current_message;
    bool _is_end{true};

    // Owns the data for a message that was stitched together from fragments.
    // This prevents the `_current_message` span from dangling.
    std::vector<std::byte> _owned_message_buffer;
};

static_assert(std::input_iterator<ubx_iterator>);

class ubx_parser
{
public:
    explicit ubx_parser() { _temp_buffer.reserve(ubx_max_message_length); }
    void add_data(std::span<const std::byte> data)
    {
        _current_view = data;
        _current_pos = _current_view.begin();
    }
    void add_data(std::span<const char> data) { add_data(std::as_bytes(data)); }

    ubx_iterator begin() { return ubx_iterator(*this); }
    ubx_iterator end() { return ubx_iterator(); }

private:
    friend class ubx_iterator;

    // Holds message fragments across calls to add_data.
    std::vector<std::byte> _temp_buffer;
    std::span<const std::byte> _current_view;
    std::span<const std::byte>::iterator _current_pos;
};

// Helper to find the UBX sync word (0xB5 0x62)
template <class T>
inline typename T::iterator find_sync(T view, typename T::iterator start_pos)
{
    const std::array sync_word = {std::byte{0xB5}, std::byte{0x62}};
    return std::search(start_pos, view.end(), sync_word.begin(), sync_word.end());
}

inline ubx_iterator::ubx_iterator(ubx_parser& parser)
    : _parser(&parser),
      _is_end(false)
{
    find_next_message();
}

inline void ubx_iterator::find_next_message()
{
    if (!_parser)
    {
        _is_end = true;
        return;
    }

    auto& leftover_buffer = _parser->_temp_buffer;
    auto& view = _parser->_current_view;
    auto& pos = _parser->_current_pos;

    while (true)  // Loop until a message is found or data is exhausted
    {
        // Phase 1: Try to complete a message using the leftovers in temp_buffer.
        if (!leftover_buffer.empty())
        {
            // Sanity check: if buffer is already too long, it's corrupt.
            if (leftover_buffer.size() >= ubx_max_message_length)
            {
                leftover_buffer.clear();
                continue;  // Restart search in phase 2
            }

            // 1. Ensure we have the header (6 bytes) to read the length.
            if (leftover_buffer.size() < 6)
            {
                size_t needed = 6 - leftover_buffer.size();
                size_t available = std::distance(pos, view.end());
                size_t to_copy = std::min(needed, available);
                leftover_buffer.insert(leftover_buffer.end(), pos, pos + to_copy);
                pos += to_copy;
                // If still not enough for a header, we need more data.
                if (leftover_buffer.size() < 6)
                {
                    _is_end = true;
                    return;
                }
            }

            // 2. Read message length from header.
            const uint16_t payload_length =
                static_cast<uint16_t>(leftover_buffer[4]) | (static_cast<uint16_t>(leftover_buffer[5]) << 8);
            const size_t total_length = static_cast<size_t>(payload_length) + 8;

            // If declared length is invalid, data is corrupt. Clear and restart search.
            // Here pos is already advanced.
            if (total_length > ubx_max_message_length)
            {
                leftover_buffer.clear();
                continue;
            }

            // 3. Try to get the rest of the message payload and checksum.
            if (leftover_buffer.size() < total_length)
            {
                size_t needed = total_length - leftover_buffer.size();
                size_t available = std::distance(pos, view.end());
                size_t to_copy = std::min(needed, available);
                leftover_buffer.insert(leftover_buffer.end(), pos, pos + to_copy);
                pos += to_copy;

                // If still incomplete, we need more data.
                if (leftover_buffer.size() < total_length)
                {
                    _is_end = true;
                    return;
                }
            }

            // 4. We now have a full message candidate in leftover_buffer. Validate it.
            if (validate_checksum(std::span<const std::byte>(leftover_buffer)))
            {
                _owned_message_buffer = std::move(leftover_buffer);
                leftover_buffer.clear();  // Important!
                parse_message(std::span<const std::byte>(_owned_message_buffer));
                return;  // Success!
            }
            // Checksum failed. Corrupt data. Clear and restart search.
            leftover_buffer.clear();
            continue;
        }

        // Phase 2: Search for new messages within the remainder of the current_view.
        if (pos >= view.end())
        {
            _is_end = true;
            return;
        }

        auto sync_pos = find_sync(view, pos);

        // If no sync word is found, we're done with this view.
        if (sync_pos == view.end())
        {
            pos = view.end();
            _is_end = true;
            return;
        }

        // We found a sync word. Check if there's enough data for a full message.
        auto remaining_dist = std::distance(sync_pos, view.end());

        // Not enough for a header? Buffer the fragment and wait for more data.
        if (remaining_dist < 6)
        {
            leftover_buffer.assign(sync_pos, view.end());
            pos = view.end();
            _is_end = true;
            return;
        }

        const uint16_t payload_length =
            static_cast<uint16_t>(*(sync_pos + 4)) | (static_cast<uint16_t>(*(sync_pos + 5)) << 8);
        const size_t total_length = static_cast<size_t>(payload_length) + 8;

        // If declared length is implausible, it's a false sync. Search again.
        if (total_length > ubx_max_message_length)
        {
            pos = sync_pos + 1;  // Advance past the first bad sync byte.
            continue;
        }

        // Is the full message available in the current view?
        if (static_cast<size_t>(remaining_dist) >= total_length)
        {
            std::span<const std::byte> frame(sync_pos, total_length);
            if (validate_checksum(frame))
            {
                pos = sync_pos + total_length;
                _owned_message_buffer.clear();  // View is sufficient, no ownership needed.
                parse_message(frame);
                return;  // Success!
            }
            // Checksum failed, false sync. Search again.
            pos = sync_pos + 1;
            continue;
        }
        // Incomplete message at the end of view. Buffer it and wait.
        leftover_buffer.assign(sync_pos, view.end());
        pos = view.end();
        _is_end = true;
        return;
    }
}

inline void ubx_iterator::parse_message(std::span<const std::byte> frame)
{
    // This function assumes 'frame' is a valid and complete UBX message.
    _current_message.msg_class = static_cast<uint8_t>(frame[2]);
    _current_message.msg_id = static_cast<uint8_t>(frame[3]);
    // The payload is located after the 6-byte header and before the 2-byte checksum.
    _current_message.payload = frame.subspan(6, frame.size() - 8);
}

}  // namespace mengyu::periph::gnss::ubx
