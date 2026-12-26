#pragma once

#include <cmath>
#include <concepts>
#include <cstddef>
#include <iomanip>
#include <ostream>
#include <sstream>
#include <string>
#include <type_traits>
#include "../core/DynamicArray.hpp"

struct Point2D {
    double x = 0.0;
    double y = 0.0;

    Point2D() = default;
    Point2D(double px, double py) : x(px), y(py) {}

    double distanceTo(const Point2D& other) const noexcept {
        double dx = x - other.x;
        double dy = y - other.y;
        return std::sqrt(dx * dx + dy * dy);
    }

    bool operator==(const Point2D& other) const noexcept {
        return x == other.x && y == other.y;
    }

    bool operator!=(const Point2D& other) const noexcept {
        return !(*this == other);
    }
};

// пользовательский тип веса для времени в пути
struct Duration {
    double seconds = 0.0;

    Duration() = default;
    explicit Duration(double sec) : seconds(sec) {}

    static Duration fromMinutes(double minutes) noexcept {
        return Duration(minutes * 60.0);
    }

    Duration operator+(const Duration& other) const noexcept {
        return Duration(seconds + other.seconds);
    }

    Duration operator-(const Duration& other) const noexcept {
        return Duration(seconds - other.seconds);
    }

    Duration operator-() const noexcept {
        return Duration(-seconds);
    }

    bool operator==(const Duration& other) const noexcept {
        return seconds == other.seconds;
    }

    bool operator!=(const Duration& other) const noexcept {
        return seconds != other.seconds;
    }

    bool operator<(const Duration& other) const noexcept {
        return seconds < other.seconds;
    }

    bool operator<=(const Duration& other) const noexcept {
        return seconds <= other.seconds;
    }

    bool operator>(const Duration& other) const noexcept {
        return seconds > other.seconds;
    }

    bool operator>=(const Duration& other) const noexcept {
        return seconds >= other.seconds;
    }

    std::string toString() const {
        std::ostringstream oss;
        double absSec = std::abs(seconds);
        if (seconds < 0.0) {
            oss << "-";
        }
        int totalSec = static_cast<int>(absSec);
        int mins = totalSec / 60;
        double rem = absSec - mins * 60;
        if (mins > 0) {
            oss << mins << "m " << std::fixed << std::setprecision(1) << rem << "s";
        } else {
            oss << std::fixed << std::setprecision(1) << absSec << "s";
        }
        return oss.str();
    }
};

inline std::ostream& operator<<(std::ostream& os, const Duration& d) {
    os << d.toString();
    return os;
}

template <typename W>
struct WeightTraits {
    static W zero() {
        return W{};
    }

    static bool isNegative(const W& value) {
        return value < W{};
    }

    static W fromDouble(double val) {
        if constexpr (std::is_arithmetic_v<W>) {
            return static_cast<W>(val);
        } else {
            return W(val);
        }
    }

    static double toDouble(const W& val) {
        if constexpr (std::is_arithmetic_v<W>) {
            return static_cast<double>(val);
        } else {
            return val.seconds;
        }
    }
};

template <>
struct WeightTraits<Duration> {
    static Duration zero() noexcept {
        return Duration(0.0);
    }

    static bool isNegative(const Duration& value) noexcept {
        return value.seconds < 0.0;
    }

    static Duration fromDouble(double val) noexcept {
        return Duration(val);
    }

    static double toDouble(const Duration& val) noexcept {
        return val.seconds;
    }
};

template <typename W>
concept GraphWeight =
    std::default_initializable<W> &&
    std::copyable<W> &&
    requires(const W& a, const W& b) {
        { a + b } -> std::convertible_to<W>;
        { a < b } -> std::convertible_to<bool>;
        { a <= b } -> std::convertible_to<bool>;
        { a > b } -> std::convertible_to<bool>;
        { a == b } -> std::convertible_to<bool>;
    };

template <typename V, typename W>
struct Edge {
    V to{};
    W weight{};

    Edge() = default;
    Edge(const V& target, const W& w) : to(target), weight(w) {}

    bool operator==(const Edge& other) const {
        return to == other.to && weight == other.weight;
    }

    bool operator!=(const Edge& other) const {
        return !(*this == other);
    }
};

template <typename V, typename W>
struct FullEdge {
    V from{};
    V to{};
    W weight{};

    FullEdge() = default;
    FullEdge(const V& src, const V& dst, const W& w) : from(src), to(dst), weight(w) {}
};

template <typename V, typename W>
struct PathResult {
    bool found = false;
    bool hasNegativeCycle = false;
    W totalWeight{};
    DynamicArray<V> path;
    DynamicArray<V> visitedOrder;
    size_t visitedCount = 0;
    size_t relaxedEdges = 0;
    double elapsedMs = 0.0;
};
