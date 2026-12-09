export module Cgr.Types;
export import std;


export namespace Cgr
{
    class Vector3D;


    class Point3D {
    public:
        enum class [[nodiscard]] Status { Success, InvalidArg, InvalidCalculation, Error };
    public:
        constexpr Point3D() noexcept = default;
        constexpr Point3D(const double x, const double y, const double z) noexcept;
    public:
        bool isFinite() const noexcept;
        double distanceTo(const Point3D& other) const noexcept;
        constexpr double distanceSquared(const Point3D& other) const noexcept;
        constexpr Point3D midpoint(const Point3D& other) const noexcept;
        bool isNear(const Point3D& other, const double epsilon = 1e-9) const noexcept;

        constexpr bool operator==(const Point3D& other) const noexcept;
        constexpr bool operator!=(const Point3D& other) const noexcept;

        constexpr Vector3D operator-(const Point3D& other) const noexcept;
        constexpr Point3D operator+(const Vector3D& vec) const noexcept;

        constexpr Point3D operator*(const double scalar) const noexcept;
        std::expected<Point3D, Point3D::Status> operator/(const double scalar) const noexcept;
        constexpr Point3D operator-() const noexcept;

        constexpr operator Vector3D() const noexcept;
    public:
        double x{};
        double y{};
        double z{};
    };


    class Vector3D {
    public:
        enum class [[nodiscard]] Status { Success, InvalidArg, InvalidCalculation, Error };
    public:
        constexpr Vector3D() noexcept = default;
        constexpr Vector3D(const double x, const double y, const double z) noexcept;
    public:
        bool isFinite() const noexcept;
        double magnitude() const noexcept;
        constexpr double magnitudeSquared() const noexcept;
        constexpr double dot(const Vector3D& other) const noexcept;
        constexpr Vector3D cross(const Vector3D& other) const noexcept;
        bool normalize() noexcept;
        std::expected<Vector3D, Status> normalized() const noexcept;

        constexpr bool operator==(const Vector3D& other) const noexcept;
        constexpr bool operator!=(const Vector3D& other) const noexcept;

        constexpr Vector3D operator-(const Vector3D& other) const noexcept;
        constexpr Vector3D operator+(const Vector3D& other) const noexcept;
        constexpr Vector3D operator+(const Point3D& point) const noexcept;

        constexpr Vector3D operator*(const double scalar) const noexcept;
        std::expected<Vector3D, Status> operator/(const double scalar) const noexcept;
        constexpr Vector3D operator-() const noexcept;

        constexpr operator Point3D() const noexcept;
    public:
        double x{};
        double y{};
        double z{};
    };


    enum class CoordinateSystem {
        LeftHanded,
        RightHanded
    };


    enum class Duplication {
        Allow,
        Disallow
    };


    class TangentBasis {
    public:
        Vector3D tangent;
        Vector3D binormal;
        Vector3D normal;
    };


    class TangentBasisEx : 
        public TangentBasis 
    {
    public:
        Point3D point;
    };


    enum class BasisesWorldUpOrientation {
        tParam,
        ClosestPoint
    };


    class ParamPoint {
    public:
        Point3D point;
        double tParam{};
    };


    class ParamLengthRatio {
    public:
        double tParam{};
        double length{};
        double lengthRatio{};
    };


    class BoundingBox3D {
    public:
        enum class [[nodiscard]] Status { Success, InvalidArg, InvalidBox, InvalidCalculation, 
            Error };
    public:
        bool isValid() const noexcept;
        bool isEmpty() const noexcept;

        std::expected<std::array<Point3D, 8>, Status> corners(
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const noexcept;

        std::expected<std::array<Point3D, 24>, Status> lineList() const noexcept;
        std::expected<double, Status> distanceTo(const Point3D& point) const noexcept;
    public:
        Point3D min;
        Point3D max;
    };


    class CameraLodSettings {
    public:
        bool isValid() const noexcept;
    public:
        Point3D cameraPos;
        double referenceDistance{ 20.0 };
        double minDistance{ 0.05 };
        double maxDistance{ 10.0 };
    };
}

namespace Cgr
{
    constexpr Point3D::Point3D(const double x, const double y, const double z) noexcept :
        x{ x },
        y{ y },
        z{ z }
    {}

    bool Point3D::isFinite() const noexcept {
        return
            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(z);
    }

    double Point3D::distanceTo(const Point3D& other) const noexcept {
        return std::hypot(
            other.x - x,
            other.y - y,
            other.z - z
        );
    }

    constexpr double Point3D::distanceSquared(const Point3D& other) const noexcept {
        return
            (other.x - x) * (other.x - x) +
            (other.y - y) * (other.y - y) +
            (other.z - z) * (other.z - z);
    }

    constexpr Point3D Point3D::midpoint(const Point3D& other) const noexcept {
        return Point3D{
            x * 0.5 + other.x * 0.5,
            y * 0.5 + other.y * 0.5,
            z * 0.5 + other.z * 0.5
        };
    }

    bool Point3D::isNear(const Point3D& other, const double epsilon) const noexcept {
        if (!isFinite() || !other.isFinite() || !std::isfinite(epsilon) || epsilon < 0.0) {
            return false;
        }

        return
            (std::abs(x - other.x)) <= epsilon &&
            (std::abs(y - other.y)) <= epsilon &&
            (std::abs(z - other.z)) <= epsilon ;
    }

    constexpr bool Point3D::operator==(const Point3D& other) const noexcept {
        return
            (x == other.x) &&
            (y == other.y) &&
            (z == other.z);
    }

    constexpr bool Point3D::operator!=(const Point3D& other) const noexcept {
        return !(*this == other);
    }

    constexpr Vector3D Point3D::operator-(const Point3D& other) const noexcept {
        return {
            x - other.x,
            y - other.y,
            z - other.z
        };
    }

    constexpr Point3D Point3D::operator+(const Vector3D& vec) const noexcept {
        return {
            x + vec.x,
            y + vec.y,
            z + vec.z
        };
    }

    constexpr Point3D Point3D::operator*(const double scalar) const noexcept {
        return {
            x * scalar,
            y * scalar,
            z * scalar
        };
    }

    std::expected<Point3D, Point3D::Status> Point3D::operator/(
        const double scalar) const noexcept
    {
        if (!std::isfinite(scalar) || scalar == 0.0) {
            return std::unexpected{ Status::InvalidArg };
        }

        const Point3D result{ 
            x / scalar, 
            y / scalar, 
            z / scalar 
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    constexpr Point3D Point3D::operator-() const noexcept {
        return { -x, -y, -z };
    }

    constexpr Point3D::operator Vector3D() const noexcept {
        return { x, y, z };
    }
}

namespace Cgr
{
    constexpr Vector3D::Vector3D(const double x, const double y, const double z) noexcept :
        x{ x },
        y{ y },
        z{ z }
    {}

    bool Vector3D::isFinite() const noexcept {
        return
            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(z);
    }

    double Vector3D::magnitude() const noexcept {
        return std::hypot(x, y, z);
    }

    constexpr double Vector3D::magnitudeSquared() const noexcept {
        return dot(*this);
    }

    constexpr double Vector3D::dot(const Vector3D& other) const noexcept {
        return (x * other.x) + (y * other.y) + (z * other.z);
    }

    constexpr Vector3D Vector3D::cross(const Vector3D& other) const noexcept {
        return {
            (y * other.z) - (z * other.y),
            (z * other.x) - (x * other.z),
            (x * other.y) - (y * other.x)
        };
    }

    bool Vector3D::normalize() noexcept {
        const auto length = std::hypot(x, y, z);
        if (!std::isfinite(length) || length == 0.0) {
            return false;
        }

        const auto invLength = 1.0 / length;
        if (!std::isfinite(invLength)) {
            return false;
        }

        const Vector3D result{
            x * invLength,
            y * invLength,
            z * invLength
        };

        if (!result.isFinite()) {
            return false;
        }

        *this = result;
        return true;
    }

    std::expected<Vector3D, Vector3D::Status> Vector3D::normalized() const noexcept {
        const auto length = std::hypot(x, y, z);

        if (!std::isfinite(length) || length == 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto invLength = 1.0 / length;

        const auto result = Vector3D{
            x * invLength,
            y * invLength,
            z * invLength
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    constexpr bool Vector3D::operator==(const Vector3D& other) const noexcept {
        return
            (x == other.x) &&
            (y == other.y) &&
            (z == other.z);
    }

    constexpr bool Vector3D::operator!=(const Vector3D& other) const noexcept {
        return !(*this == other);
    }

    constexpr Vector3D Vector3D::operator-(const Vector3D& other) const noexcept {
        return {
            x - other.x,
            y - other.y,
            z - other.z
        };
    }

    constexpr Vector3D Vector3D::operator+(const Vector3D& other) const noexcept {
        return {
            x + other.x,
            y + other.y,
            z + other.z
        };
    }

    constexpr Vector3D Vector3D::operator+(const Point3D& point) const noexcept {
        return {
            x + point.x,
            y + point.y,
            z + point.z
        };
    }

    constexpr Vector3D Vector3D::operator*(const double scalar) const noexcept {
        return {
            x * scalar,
            y * scalar,
            z * scalar
        };
    }

    std::expected<Vector3D, Vector3D::Status> Vector3D::operator/(
        const double scalar) const noexcept 
    {
        if (!std::isfinite(scalar) || scalar == 0.0) {
            return std::unexpected{ Status::InvalidArg };
        }

        const Vector3D result{
            x / scalar,
            y / scalar,
            z / scalar
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    constexpr Vector3D Vector3D::operator-() const noexcept {
         return { -x, -y, -z };
    }

    constexpr Vector3D::operator Point3D() const noexcept {
        return { x, y, z };
    }
}

namespace Cgr
{
    bool BoundingBox3D::isValid() const noexcept {
        return 
            min.isFinite() &&
            max.isFinite() &&
            min.x <= max.x &&
            min.y <= max.y &&
            min.z <= max.z;
    }

    bool BoundingBox3D::isEmpty() const noexcept {
        if (!isValid()) {
            return true;
        }

        return 
            min.x >= max.x ||
            min.y >= max.y ||
            min.z >= max.z;
    }

    std::expected<std::array<Point3D, 8>, BoundingBox3D::Status> BoundingBox3D::corners(
        const CoordinateSystem system) const noexcept
    {
        if (!isValid()) {
            return std::unexpected{ Status::InvalidBox };
        }

        switch (system) {
        case CoordinateSystem::LeftHanded:
            return std::array<Point3D, 8>{{
                { min.x, min.y, min.z }, // 0
                { min.x, max.y, min.z }, // 1
                { max.x, max.y, min.z }, // 2
                { max.x, min.y, min.z }, // 3

                { max.x, max.y, max.z }, // 4
                { min.x, max.y, max.z }, // 5
                { min.x, min.y, max.z }, // 6
                { max.x, min.y, max.z }  // 7
            }};
        case CoordinateSystem::RightHanded:
            return std::array<Point3D, 8>{{
                { min.x, min.y, min.z }, // 0
                { max.x, min.y, min.z }, // 3
                { max.x, max.y, min.z }, // 2
                { min.x, max.y, min.z }, // 1

                { max.x, max.y, max.z }, // 4
                { max.x, min.y, max.z }, // 7
                { min.x, min.y, max.z }, // 6
                { min.x, max.y, max.z }  // 5
            }};
        default:
            return std::unexpected{ Status::InvalidArg };
        }

        return std::unexpected{ Status::Error };
    }

    std::expected<std::array<Point3D, 24>, BoundingBox3D::Status> 
        BoundingBox3D::lineList() const noexcept
    {
        if (!isValid()) {
            return std::unexpected{ Status::InvalidBox };
        }

        return std::array<Point3D, 24>{{
            { min.x, min.y, min.z }, // 0
            { min.x, max.y, min.z }, // 1

            { min.x, max.y, min.z }, // 1
            { max.x, max.y, min.z }, // 2

            { max.x, max.y, min.z }, // 2
            { max.x, min.y, min.z }, // 3

            { max.x, min.y, min.z }, // 3
            { min.x, min.y, min.z }, // 0

            { max.x, max.y, max.z }, // 4
            { min.x, max.y, max.z }, // 5

            { min.x, max.y, max.z }, // 5
            { min.x, min.y, max.z }, // 6

            { min.x, min.y, max.z }, // 6
            { max.x, min.y, max.z }, // 7

            { max.x, min.y, max.z }, // 7
            { max.x, max.y, max.z }, // 4

            { min.x, min.y, min.z }, // 0
            { min.x, min.y, max.z }, // 6

            { min.x, max.y, min.z }, // 1
            { min.x, max.y, max.z }, // 5

            { max.x, max.y, min.z }, // 2
            { max.x, max.y, max.z }, // 4

            { max.x, min.y, min.z }, // 3
            { max.x, min.y, max.z }  // 7
        }};
    }

    std::expected<double, BoundingBox3D::Status> BoundingBox3D::distanceTo(
        const Point3D& point) const noexcept
    {
        if (!point.isFinite() || !isValid()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const double closestX = std::clamp(point.x, min.x, max.x);
        const double closestY = std::clamp(point.y, min.y, max.y);
        const double closestZ = std::clamp(point.z, min.z, max.z);

        const double dx = point.x - closestX;
        const double dy = point.y - closestY;
        const double dz = point.z - closestZ;

        const double distance = std::hypot(dx, dy, dz);
        if (!std::isfinite(distance)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return distance;
    }
}

namespace Cgr
{
    bool CameraLodSettings::isValid() const noexcept {
        return (cameraPos.isFinite() &&
            std::isfinite(referenceDistance) && referenceDistance > 0.0 &&
            std::isfinite(minDistance) && minDistance >= 0.0 &&
            std::isfinite(maxDistance) && minDistance <= maxDistance);
    }
}