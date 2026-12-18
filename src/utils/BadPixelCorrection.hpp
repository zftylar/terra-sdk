#pragma once

#include <algorithm>
#include <vector>

namespace terra
{
namespace utils
{
/** 过滤未使用的协议槽位并为逐段插值排序、去重。 */
inline void normalizeBadPixels(std::vector<int> &pixels)
{
    pixels.erase(std::remove_if(pixels.begin(), pixels.end(), [](int pixel) { return pixel <= 0; }), pixels.end());
    std::sort(pixels.begin(), pixels.end());
    pixels.erase(std::unique(pixels.begin(), pixels.end()), pixels.end());
}

/** 按已排序的坏点逐段插值，边缘使用最近的正常像素。 */
inline void correctBadPixels(std::vector<double> &spectrum, const std::vector<int> &pixels, bool inverted)
{
    const size_t size = spectrum.size();
    const auto end = std::lower_bound(pixels.begin(), pixels.end(), size,
        [](int pixel, size_t count) { return static_cast<size_t>(pixel) < count; });
    const size_t count = static_cast<size_t>(end - pixels.begin());
    if (size < 2 || count == size)
    {
        return;
    }
    const auto indexOf = [&](size_t offset)
    {
        return inverted ? size - 1 - static_cast<size_t>(pixels[count - 1 - offset]) : static_cast<size_t>(pixels[offset]);
    };
    size_t cursor = 0;
    while (cursor < count)
    {
        const size_t first = indexOf(cursor++);
        size_t last = first;
        while (cursor < count && indexOf(cursor) == last + 1)
        {
            last = indexOf(cursor++);
        }
        if (first == 0 || last + 1 == size)
        {
            const double neighbor = first == 0 ? spectrum[last + 1] : spectrum[first - 1];
            std::fill(spectrum.begin() + first, spectrum.begin() + last + 1, neighbor);
        }
        else
        {
            const double left = spectrum[first - 1];
            const double right = spectrum[last + 1];
            for (size_t pixel = first; pixel <= last; ++pixel)
            {
                const double weight = static_cast<double>(pixel - first + 1) / (last - first + 2);
                spectrum[pixel] = left + (right - left) * weight;
            }
        }
    }
}
}
}
