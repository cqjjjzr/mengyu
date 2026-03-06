#pragma once

namespace
{
// Taken from https://howardhinnant.github.io/date_algorithms.html#days_from_civil
template <class Int>
constexpr Int days_from_civil(Int y, unsigned m, unsigned d) noexcept
{
    static_assert(
        std::numeric_limits<unsigned>::digits >= 18, "This algorithm has not been ported to a 16 bit unsigned integer"
    );
    static_assert(
        std::numeric_limits<Int>::digits >= 20, "This algorithm has not been ported to a 16 bit signed integer"
    );
    y -= m <= 2;
    const Int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);             // [0, 399]
    const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;  // [0, 365]
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;            // [0, 146096]
    return era * 146097 + static_cast<Int>(doe) - 719468;
}
timeval utc_to_timeval(int year, int month, int day, int hour, int minute, int second, int millisecond)
{
    auto total_days = days_from_civil<long long>(year, month, day);
    long long total_seconds = total_days * 86400LL;
    total_seconds += hour * 3600;
    total_seconds += minute * 60;
    total_seconds += second;
    timeval result;
    result.tv_sec = static_cast<long>(total_seconds);
    result.tv_usec = static_cast<long>(millisecond * 1000);
    return result;
}
}  // namespace
