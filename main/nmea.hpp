#pragma once

#include <vector>
#include <numeric>
#include <algorithm>
#include <span>

namespace mengyu::periph::gnss::nmea
{
constexpr size_t nmea_max_line_length = 256;
using nmea_sentence_view = std::vector<std::string_view>;

inline bool validate_checksum(std::span<const char> sentence_view)
{
    if (sentence_view.empty() || sentence_view.front() != '$')
        return false;
    auto checksum_separator_pos = std::ranges::find(sentence_view, '*');
    if (checksum_separator_pos == sentence_view.end())
        return false;

    std::span payload(sentence_view.begin() + 1, checksum_separator_pos);
    auto checksum_start = checksum_separator_pos + 1;
    if (std::distance(checksum_start, sentence_view.end()) < 2)  // checksum does not exist?
        return false;

    auto checksum_start_ptr = &*checksum_start;
    auto checksum_end_ptr = checksum_start_ptr + 2;
    uint8_t expected = 0;
    if (auto [res_end_ptr, ec] = std::from_chars(checksum_start_ptr, checksum_end_ptr, expected, 16);
        res_end_ptr != checksum_end_ptr || ec != std::errc())
        return false;  // Hex conversion failed

    uint8_t actual = 0;
    for (char c : payload)
        actual ^= c;
    return actual == expected;
}

class nmea_parser;
class nmea_iterator
{
public:
    using iterator_category = std::input_iterator_tag;
    using value_type = nmea_sentence_view;
    using difference_type = std::ptrdiff_t;
    using pointer = const value_type*;
    using reference = const value_type&;

    nmea_iterator() = default;
    explicit nmea_iterator(nmea_parser& parser);

    reference operator*() const { return _current_sentence; }
    pointer operator->() const { return &_current_sentence; }

    nmea_iterator& operator++()
    {
        find_next_sentence();
        return *this;
    }
    nmea_iterator operator++(int)
    {
        nmea_iterator tmp = *this;
        ++*this;
        return tmp;
    }

    friend bool operator==(const nmea_iterator& a, const nmea_iterator& b)
    {
        if (a._is_end && b._is_end)
            return true;
        return a._parser == b._parser && a._is_end == b._is_end;
    }

    friend bool operator!=(const nmea_iterator& a, const nmea_iterator& b) { return !(a == b); }

private:
    void find_next_sentence();
    void parse_line(std::span<char> line);

    nmea_parser* _parser{nullptr};
    nmea_sentence_view _current_sentence;
    bool _is_end{true};
};

static_assert(std::input_iterator<nmea_iterator>);

class nmea_parser
{
public:
    explicit nmea_parser() { _temp_buffer.reserve(nmea_max_line_length + 1); }

    void add_data(std::span<char> data)
    {
        _current_view = data;
        _current_pos = _current_view.begin();
    }

    nmea_iterator begin() { return nmea_iterator(*this); }
    nmea_iterator end() { return nmea_iterator(); }

private:
    friend class nmea_iterator;

    std::vector<char> _temp_buffer;
    std::vector<char> _combined_buffer;
    std::span<char> _current_view;
    std::span<char>::iterator _current_pos;
};

inline std::span<char>::iterator find_crlf(const std::span<char>& view, std::span<char>::iterator start_pos)
{
    for (auto it = start_pos; it != view.end() && it + 1 != view.end(); ++it)
        if (*it == '\r' && *(it + 1) == '\n')
            // ReSharper disable once CppDFALocalValueEscapesFunction
            return it;
    return view.end();
}

inline nmea_iterator::nmea_iterator(nmea_parser& parser)
    : _parser(&parser),
      _is_end(false)
{
    find_next_sentence();
}

inline void nmea_iterator::find_next_sentence()
{
    // Note: either parse_line or _is_end = true must be done before return!
    if (!_parser)
    {
        _is_end = true;
        return;
    }

    // Phase 1: Try to complete a line using the leftovers in temp_buffer.
    if (!_parser->_temp_buffer.empty())
    {
        if (_parser->_temp_buffer.size() > nmea_max_line_length)
        {
            // Leftover fragment is already too long, discard it.
            _parser->_temp_buffer.clear();
        }
        else
        {
            auto& view = _parser->_current_view;
            auto& pos = _parser->_current_pos;

            if (auto end_in_view = find_crlf(view, pos); end_in_view != view.end())
            {
                if (auto completion_len = std::distance(pos, end_in_view);
                    _parser->_temp_buffer.size() + completion_len > nmea_max_line_length)
                {
                    // Line too long, discard it & skip forward.
                    _parser->_temp_buffer.clear();
                    pos = end_in_view + 2;
                }
                else
                {
                    // Stitch the line together, validate, and parse.
                    std::vector<char>& combined = _parser->_combined_buffer;  // Must use a reference to handle lifetime
                    combined.clear();
                    combined.reserve(_parser->_temp_buffer.size() + completion_len);
                    combined.assign(_parser->_temp_buffer.begin(), _parser->_temp_buffer.end());
                    combined.insert(combined.end(), pos, end_in_view);

                    _parser->_temp_buffer.clear();
                    pos = end_in_view + 2;

                    if (validate_checksum(combined))
                    {
                        parse_line(combined);
                        return;  // success
                    }
                }
            }
            else
            {
                // Still no CRLF. Append new data to temp_buffer.
                _parser->_temp_buffer.insert(_parser->_temp_buffer.end(), pos, view.end());
                pos = view.end();  // Consumed all of new chunk.
                if (_parser->_temp_buffer.size() > nmea_max_line_length)
                    _parser->_temp_buffer.clear();
                _is_end = true;  // No more data to process this cycle.
                return;
            }
        }
    }

    // Phase 2: Search for new lines within the remainder of the current_view.
    while (_parser->_current_pos < _parser->_current_view.end())
    {
        auto& view = _parser->_current_view;
        auto& pos = _parser->_current_pos;

        auto sol_pos = std::find(pos, view.end(), '$');
        if (sol_pos == view.end())
        {
            pos = view.end();  // No more sentences in this chunk.
            break;
        }

        if (auto eol_pos = find_crlf(view, sol_pos); eol_pos != view.end())
        {
            std::span line_view(sol_pos, eol_pos);
            pos = eol_pos + 2;  // advance parser

            if (line_view.size() > nmea_max_line_length)
                continue;  // Line too long, discard and skip;

            if (validate_checksum(line_view))
            {
                parse_line(line_view);
                return;  // success
            }
        }
        else
        {  // Incomplete line at the end of the buffer.
            if (std::span fragment(sol_pos, view.end());
                fragment.size() <= nmea_max_line_length)  // discard fragments that are too long
                _parser->_temp_buffer.assign(fragment.begin(), fragment.end());
            pos = view.end();
            break;
        }
    }

    // Phase 3: No more complete sentences found in this chunk.
    _is_end = true;
}

inline void nmea_iterator::parse_line(std::span<char> line)
{
    _current_sentence.clear();
    if (line.empty())
        return;
    auto payload_end = std::ranges::find(line, '*');
    auto payload_start = line.begin() + 1;  // Skip '$'
    auto field_start = payload_start;
    for (auto it = payload_start; it != payload_end; ++it)
    {
        if (*it != ',')
            continue;
        _current_sentence.emplace_back(field_start, it);
        field_start = it + 1;
    }
    _current_sentence.emplace_back(field_start, payload_end);
}

inline size_t write_nmea(std::span<char> buffer, nmea_sentence_view const& sentence)
{
    // $<field1>,<field2>,...<fieldN>*<checksum><cr><lf>
    size_t total_length = 1;  // for '$'
    for (const auto& field : sentence)
        total_length += field.size();
    if (!sentence.empty())
        total_length += sentence.size() - 1;  // for commas
    total_length += 5;                        // *<checksum><cr><lf>

    if (buffer.size() < total_length)
        return 0;

    char* write_ptr = buffer.data();
    char const* buffer_start = write_ptr;

    *write_ptr++ = '$';
    uint8_t checksum = 0;
    bool is_first_field = true;
    for (const auto& field : sentence)
    {
        if (!is_first_field)
        {
            *write_ptr++ = ',';
            checksum ^= static_cast<uint8_t>(',');
        }
        else
            is_first_field = false;
        for (char c : field)
        {
            *write_ptr++ = c;
            checksum ^= static_cast<uint8_t>(c);
        }
    }
    *write_ptr++ = '*';
    if (int chars_written = snprintf(write_ptr, 3, "%02X", checksum); chars_written != 2) [[unlikely]]
        return 0;
    write_ptr += 2;
    *write_ptr++ = '\r';
    *write_ptr++ = '\n';
    return static_cast<size_t>(write_ptr - buffer_start);
}

}  // namespace mengyu::periph::gnss::nmea
