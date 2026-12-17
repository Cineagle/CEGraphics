export module Cgr.Types;
export import std;


export namespace Cgr
{
    enum class BasisesWorldUpOrientation { tParam, ClosestPoint };
    enum class CoordinateSystem { LeftHanded, RightHanded };
    enum class RotationOrder { XYZ, YZX, ZXY, XZY, YXZ, ZYX };


    class Vector3D;


    class Point3D {
    public:
        enum class [[nodiscard]] Status { Success, InvalidArg, InvalidCalculation, Error };
    public:
        constexpr Point3D() noexcept = default;
        constexpr Point3D(const double x, const double y, const double z) noexcept;
    public:
        [[nodiscard]] bool isFinite() const noexcept;
        [[nodiscard]] bool isNear(const Point3D& other, const double epsilon = 1e-9) const noexcept;
        [[nodiscard]] double distanceTo(const Point3D& other) const noexcept;
        [[nodiscard]] constexpr double distanceSquared(const Point3D& other) const noexcept;
        [[nodiscard]] constexpr Point3D midpoint(const Point3D& other) const noexcept;

        [[nodiscard]] constexpr bool operator==(const Point3D& other) const noexcept;
        [[nodiscard]] constexpr bool operator!=(const Point3D& other) const noexcept;

        [[nodiscard]] constexpr Vector3D operator-(const Point3D& other) const noexcept;
        [[nodiscard]] constexpr Point3D operator+(const Vector3D& vec) const noexcept;

        [[nodiscard]] constexpr Point3D operator*(const double scalar) const noexcept;
        std::expected<Point3D, Point3D::Status> operator/(const double scalar) const noexcept;
        [[nodiscard]] constexpr Point3D operator-() const noexcept;

        [[nodiscard]] constexpr operator Vector3D() const noexcept;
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
        [[nodiscard]] bool isFinite() const noexcept;
        [[nodiscard]] bool isNear(const Vector3D& other, const double epsilon = 1e-9) const noexcept;
        [[nodiscard]] double magnitude() const noexcept;
        [[nodiscard]] constexpr double magnitudeSquared() const noexcept;
        [[nodiscard]] constexpr double dot(const Vector3D& other) const noexcept;
        [[nodiscard]] constexpr Vector3D cross(const Vector3D& other) const noexcept;
        Status normalize() noexcept;
        std::expected<Vector3D, Status> normalized() const noexcept;

        [[nodiscard]] constexpr bool operator==(const Vector3D& other) const noexcept;
        [[nodiscard]] constexpr bool operator!=(const Vector3D& other) const noexcept;

        [[nodiscard]] constexpr Vector3D operator-(const Vector3D& other) const noexcept;
        [[nodiscard]] constexpr Vector3D operator+(const Vector3D& other) const noexcept;
        [[nodiscard]] constexpr Vector3D operator+(const Point3D& point) const noexcept;

        [[nodiscard]] constexpr Vector3D operator*(const double scalar) const noexcept;
        std::expected<Vector3D, Status> operator/(const double scalar) const noexcept;
        [[nodiscard]] constexpr Vector3D operator-() const noexcept;

        [[nodiscard]] constexpr operator Point3D() const noexcept;
    public:
        double x{};
        double y{};
        double z{};
    };


    class AxisAngle {
    public:
        Vector3D axis{ 1.0, 0.0, 0.0 };
        double angleRadians{};
    };



    class EulerAngle {
    public:
        constexpr EulerAngle() noexcept = default;

        constexpr EulerAngle(
            const double x,
            const double y,
            const double z,
            const RotationOrder order = RotationOrder::XYZ) noexcept;
    public:
        [[nodiscard]] bool isFinite() const noexcept;
    public:
        double x{};
        double y{};
        double z{};
        RotationOrder order{ RotationOrder::XYZ };
    };


    class Quaternion {
    public:
        enum class [[nodiscard]] Status { Success, InvalidArg, InvalidCalculation, ZeroLength, Error };
    public:
        constexpr Quaternion() noexcept = default;

        constexpr Quaternion(
            const double x,
            const double y,
            const double z,
            const double w) noexcept;
    public:
        [[nodiscard]] static constexpr Quaternion identity() noexcept;

        static std::expected<Quaternion, Status> fromAxisAngle(
            const Vector3D& axis,
            const double angleRadians) noexcept;

        std::expected<AxisAngle, Status> toAxisAngle() const noexcept;

        [[nodiscard]] static std::expected<Quaternion, Status> fromTwoVectors(
            const Vector3D& from,
            const Vector3D& to) noexcept;

        static std::expected<Quaternion, Status> fromEuler(const EulerAngle& angles) noexcept;

        std::expected<EulerAngle, Quaternion::Status> toEuler(
            const RotationOrder order = RotationOrder::XYZ) const noexcept;

        [[nodiscard]] bool isFinite() const noexcept;
        [[nodiscard]] bool isUnit(const double epsilon = 1e-6) const noexcept;

        [[nodiscard]] bool isNear(
            const Quaternion& other,
            const double epsilon = 1e-9) const noexcept;

        [[nodiscard]] bool isSameRotation(
            const Quaternion& other,
            const double epsilon = 1e-9) const noexcept;

        [[nodiscard]] constexpr double dot(const Quaternion& other) const noexcept;
        [[nodiscard]] constexpr double magnitudeSquared() const noexcept;
        [[nodiscard]] double magnitude() const noexcept;

        [[nodiscard]] constexpr Quaternion conjugate() const noexcept;
        std::expected<Quaternion, Status> inverse() const noexcept;
        Status normalize() noexcept;
        std::expected<Quaternion, Status> normalized() const noexcept;
        std::expected<Vector3D, Status> rotate(const Vector3D& vec) const noexcept;

        static std::expected<double, Status> angleBetween(
            const Quaternion& q1,
            const Quaternion& q2) noexcept;

        static std::expected<Quaternion, Status> slerp(
            const Quaternion& q1,
            const Quaternion& q2,
            const double tParam,
            const bool shortestPath = true) noexcept;

        [[nodiscard]] constexpr bool operator==(const Quaternion& other) const noexcept;
        [[nodiscard]] constexpr bool operator!=(const Quaternion& other) const noexcept;

        [[nodiscard]] constexpr Quaternion operator+(const Quaternion& other) const noexcept;
        [[nodiscard]] constexpr Quaternion operator-(const Quaternion& other) const noexcept;

        [[nodiscard]] constexpr Quaternion operator*(const double scalar) const noexcept;
        [[nodiscard]] constexpr Quaternion operator*(const Quaternion& other) const noexcept;
        std::expected<Quaternion, Status> operator/(const double scalar) const noexcept;
        [[nodiscard]] constexpr Quaternion operator-() const noexcept;
    public:
        double x{};
        double y{};
        double z{};
        double w{ 1.0 };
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


    class ParamPoint {
    public:
        double tParam{};
        Point3D point;
    };


    class ParamLengthRatio {
    public:
        double tParam{};
        double length{};
        double lengthRatio{};
    };


    class ParamAngleRatio {
    public:
        double tParam{};
        double angle{};
        double ratio{};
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

    // Checks whether all three coordinates (x, y, z) of two 3D points are 
    // equal within the specified tolerance (box-shaped check per axis). 
    // Returns false if any coordinate or the tolerance is non-finite or negative.
    bool Point3D::isNear(const Point3D& other, const double epsilon) const noexcept {
        if (!isFinite() || !other.isFinite() || !std::isfinite(epsilon) || epsilon < 0.0) {
            return false;
        }

        return
            (std::abs(x - other.x)) <= epsilon &&
            (std::abs(y - other.y)) <= epsilon &&
            (std::abs(z - other.z)) <= epsilon;
    }

    // Returns the straight-line Euclidean distance between this 3D point and 
    // the target point using overflow-safe 3-argument hypot calculation.
    double Point3D::distanceTo(const Point3D& other) const noexcept {
        return std::hypot(
            other.x - x,
            other.y - y,
            other.z - z
        );
    }

    // Returns the squared straight-line distance between two 3D points without 
    // computing a square root. Useful for fast distance comparisons (e.g., 
    // finding the nearest point) where exact distance values are not needed.
    constexpr double Point3D::distanceSquared(const Point3D& other) const noexcept {
        return
            (other.x - x) * (other.x - x) +
            (other.y - y) * (other.y - y) +
            (other.z - z) * (other.z - z);
    }

    // Returns the 3D point located halfway along the straight line between this 
    // point and the target point, avoiding intermediate addition overflow.
    constexpr Point3D Point3D::midpoint(const Point3D& other) const noexcept {
        return Point3D{
            x * 0.5 + other.x * 0.5,
            y * 0.5 + other.y * 0.5,
            z * 0.5 + other.z * 0.5
        };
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

    // Subtracts the target point from this point, returning the 3D displacement 
    // vector pointing from other to this point.
    constexpr Vector3D Point3D::operator-(const Point3D& other) const noexcept {
        return {
            x - other.x,
            y - other.y,
            z - other.z
        };
    }

    // Offsets this 3D point by the given displacement vector, returning the 
    // resulting translated point.
    constexpr Point3D Point3D::operator+(const Vector3D& vec) const noexcept {
        return {
            x + vec.x,
            y + vec.y,
            z + vec.z
        };
    }

    // Scales all three coordinates (x, y, z) of this 3D point relative to the 
    // world origin by the given scalar factor.
    constexpr Point3D Point3D::operator*(const double scalar) const noexcept {
        return {
            x * scalar,
            y * scalar,
            z * scalar
        };
    }

    // Divides all three coordinates (x, y, z) of this 3D point by the given 
    // scalar relative to the world origin. Returns an error if the scalar is 
    // zero, non-finite, or the resulting coordinates overflow.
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

    // Checks whether all three components (x, y, z) of two 3D vectors are 
    // equal within the specified tolerance (box-shaped check per axis). 
    // Returns false if any component or the tolerance is non-finite or negative.
    bool Vector3D::isNear(const Vector3D& other, const double epsilon) const noexcept {
        if (!isFinite() || !other.isFinite() || !std::isfinite(epsilon) || epsilon < 0.0) {
            return false;
        }

        return
            std::abs(x - other.x) <= epsilon &&
            std::abs(y - other.y) <= epsilon &&
            std::abs(z - other.z) <= epsilon;
    }

    // Returns the 3D Euclidean length (magnitude) of the vector using 
    // overflow-safe 3-argument hypot calculation.
    double Vector3D::magnitude() const noexcept {
        return std::hypot(x, y, z);
    }

    // Returns the squared length (magnitude) of the vector without computing 
    // a square root. Useful for fast length comparisons and checking whether 
    // the vector is zero-length.
    constexpr double Vector3D::magnitudeSquared() const noexcept {
        return dot(*this);
    }

    // Computes the 3D dot product between two vectors. Positive values (> 0) 
    // mean they point in a similar direction (< 90 deg), zero (== 0) means 
    // perpendicular (90 deg), and negative values (< 0) mean opposite directions.
    constexpr double Vector3D::dot(const Vector3D& other) const noexcept {
        return (x * other.x) + (y * other.y) + (z * other.z);
    }

    // Computes the 3D cross product, returning a vector perpendicular to both 
    // input vectors (following the right-hand rule). Its length equals the 
    // parallelogram area spanned by the vectors (zero when parallel).
    constexpr Vector3D Vector3D::cross(const Vector3D& other) const noexcept {
        return {
            (y * other.z) - (z * other.y),
            (z * other.x) - (x * other.z),
            (x * other.y) - (y * other.x)
        };
    }

    // Scales this vector in place to have a unit length of 1.0 while keeping 
    // its direction. Leaves the vector unchanged and returns an error if its 
    // length is zero or any component is non-finite.
    Vector3D::Status Vector3D::normalize() noexcept {
        const auto unit = normalized();
        if (!unit) {
            return unit.error();
        }

        *this = *unit;
        return Status::Success;
    }

    // Returns a unit-length copy of this vector (scaled to length 1.0) while 
    // keeping its direction. Returns an error if its length is zero or any 
    // component is non-finite.
    std::expected<Vector3D, Vector3D::Status> Vector3D::normalized() const noexcept {
        if (!isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }
        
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

    // Subtracts the target vector from this vector component-wise (x, y, z), 
    // returning the difference vector pointing from the tip of other to the 
    // tip of this vector.
    constexpr Vector3D Vector3D::operator-(const Vector3D& other) const noexcept {
        return {
            x - other.x,
            y - other.y,
            z - other.z
        };
    }

    // Adds two 3D vectors component-wise (x, y, z), returning the combined 
    // displacement vector starting at the tail of this vector and ending at 
    // the tip of other (when other is placed at the tip of this vector).
    constexpr Vector3D Vector3D::operator+(const Vector3D& other) const noexcept {
        return {
            x + other.x,
            y + other.y,
            z + other.z
        };
    }

    // Adds a 3D point's coordinates to this vector component-wise, returning a 
    // Vector3D (useful for commutative expressions like vec + point; prefer 
    // Point3D::operator+ when translating a point into a new Point3D).
    constexpr Vector3D Vector3D::operator+(const Point3D& point) const noexcept {
        return {
            x + point.x,
            y + point.y,
            z + point.z
        };
    }

    // Scales all three vector components (x, y, z) by the given scalar factor, 
    // changing its length (and reversing its direction if scalar < 0). Useful 
    // for adjusting speed, step size, or force magnitude along the same axis.
    constexpr Vector3D Vector3D::operator*(const double scalar) const noexcept {
        return {
            x * scalar,
            y * scalar,
            z * scalar
        };
    }

    // Divides all three vector components (x, y, z) by the given scalar, 
    // shortening or lengthening the vector along the same axis (reversing it 
    // if scalar < 0). Returns an error if the scalar is zero, non-finite, or 
    // the resulting components overflow.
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

    // Negates all three vector components (-x, -y, -z), returning a vector of 
    // the exact same length pointing in the opposite direction.
    constexpr Vector3D Vector3D::operator-() const noexcept {
         return { -x, -y, -z };
    }

    constexpr Vector3D::operator Point3D() const noexcept {
        return { x, y, z };
    }
}

namespace Cgr
{
    constexpr EulerAngle::EulerAngle(
        const double x,
        const double y,
        const double z,
        const RotationOrder order) noexcept :

        x{ x },
        y{ y },
        z{ z },
        order{ order }
    {}

    bool EulerAngle::isFinite() const noexcept {
        return
            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(z);
    }
}

namespace Cgr
{
    constexpr Quaternion::Quaternion(
        const double x,
        const double y,
        const double z,
        const double w) noexcept :
        x{ x },
        y{ y },
        z{ z },
        w{ w }
    {}

    constexpr Quaternion Quaternion::identity() noexcept {
        return { 0.0, 0.0, 0.0, 1.0 };
    }

    // Creates a unit quaternion representing a 3D rotation around the given 
    // axis by any finite angle (in radians, including negative angles and 
    // multi-turn rotations > 360 deg). Normalizes the axis automatically and 
    // returns an error if the axis has zero length or inputs are non-finite.
    std::expected<Quaternion, Quaternion::Status> Quaternion::fromAxisAngle(
        const Vector3D& axis,
        const double angleRadians) noexcept
    {
        if (!axis.isFinite() || !std::isfinite(angleRadians)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto unitAxis = axis.normalized();
        if (!unitAxis) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto halfAngle = 0.5 * angleRadians;
        const auto sinHalf = std::sin(halfAngle);
        const auto cosHalf = std::cos(halfAngle);

        const Quaternion result{
            unitAxis->x * sinHalf,
            unitAxis->y * sinHalf,
            unitAxis->z * sinHalf,
            cosHalf
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    // Decomposes this rotation quaternion into a unit rotation axis and the shortest
    // rotation angle (in radians, within [0, pi]). Automatically normalizes the
    // quaternion and returns a fallback axis {1, 0, 0} with angle 0.0 for an identity
    // rotation. Returns an error if the quaternion is non-finite or zero-length.
    std::expected<AxisAngle, Quaternion::Status> Quaternion::toAxisAngle() const noexcept {
        const auto unit = normalized();
        if (!unit) {
            return std::unexpected{ unit.error() };
        }

        auto quat = *unit;
        if (quat.w < 0.0) {
            quat = -quat;
        }

        const double vecLength = std::hypot(quat.x, quat.y, quat.z);
        if (!std::isfinite(vecLength)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double angle = 2.0 * std::atan2(vecLength, quat.w);
        if (!std::isfinite(angle)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (vecLength <= 1e-12) {
            return AxisAngle{
                .axis{ Vector3D{ 1.0, 0.0, 0.0 } },
                .angleRadians{ 0.0 }
            };
        }

        const double invLength = 1.0 / vecLength;

        const Vector3D axis{
            quat.x * invLength,
            quat.y * invLength,
            quat.z * invLength
        };

        if (!axis.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return AxisAngle{
            .axis{ axis },
            .angleRadians{ angle }
        };
    }

    // Builds the shortest-arc unit rotation quaternion that rotates direction `from`
    // into direction `to`. Input vectors do not need to be pre-normalized.
    // Handles parallel (0 deg) and anti-parallel (180 deg) vectors safely without
    // trigonometric singularities. Returns an error if either vector is non-finite
    // or zero-length.
    std::expected<Quaternion, Quaternion::Status> Quaternion::fromTwoVectors(
        const Vector3D& from,
        const Vector3D& to) noexcept
    {
        if (!from.isFinite() || !to.isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto unitFrom = from.normalized();
        if (!unitFrom) {
            return std::unexpected{ Status::ZeroLength };
        }

        const auto unitTo = to.normalized();
        if (!unitTo) {
            return std::unexpected{ Status::ZeroLength };
        }

        const auto& u = *unitFrom;
        const auto& v = *unitTo;

        const auto cosTheta = u.dot(v);
        if (!std::isfinite(cosTheta)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (cosTheta <= -1.0 + 1e-12) {
            Vector3D orthoAxis = Vector3D{ 1.0, 0.0, 0.0 }.cross(u);
            if (orthoAxis.magnitudeSquared() <= 1e-12) {
                orthoAxis = Vector3D{ 0.0, 1.0, 0.0 }.cross(u);
            }

            const auto unitAxis = orthoAxis.normalized();
            if (!unitAxis) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            return Quaternion{ unitAxis->x, unitAxis->y, unitAxis->z, 0.0 };
        }

        const auto crossVec = u.cross(v);
        const auto w = 1.0 + cosTheta;

        return Quaternion{ crossVec.x, crossVec.y, crossVec.z, w }.normalized();
    }

    // Creates a unit quaternion from Euler angles (in radians) matching the 
    // specified RotationOrder.
    // In row-major matrix composition, order XYZ means X * Y * Z (basis X mapped
    // into Y, then into outer basis Z). Since quaternion multiplication
    // q_outer * q_inner maps the inner basis into the outer basis, the equivalent
    // composition is qz * qy * qx.
    std::expected<Quaternion, Quaternion::Status> Quaternion::fromEuler(
        const EulerAngle& angles) noexcept
    {
        if (!angles.isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const double hx = angles.x * 0.5;
        const double hy = angles.y * 0.5;
        const double hz = angles.z * 0.5;

        const Quaternion qx{ std::sin(hx), 0.0, 0.0, std::cos(hx) };
        const Quaternion qy{ 0.0, std::sin(hy), 0.0, std::cos(hy) };
        const Quaternion qz{ 0.0, 0.0, std::sin(hz), std::cos(hz) };

        Quaternion combined{};
        switch (angles.order) {
        case RotationOrder::XYZ: combined = qz * qy * qx; break;
        case RotationOrder::YZX: combined = qx * qz * qy; break;
        case RotationOrder::ZXY: combined = qy * qx * qz; break;
        case RotationOrder::XZY: combined = qy * qz * qx; break;
        case RotationOrder::YXZ: combined = qz * qx * qy; break;
        case RotationOrder::ZYX: combined = qx * qy * qz; break;
        default:
            return std::unexpected{ Status::InvalidArg };
        }

        const auto unit = combined.normalized();
        if (!unit) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return *unit;
    }

    // Converts this quaternion to Euler angles (rx, ry, rz) in radians 
    // matching the specified RotationOrder (compatible with row-major
    // matrix composition X * Y * Z for XYZ).
    std::expected<EulerAngle, Quaternion::Status> Quaternion::toEuler(
        const RotationOrder order) const noexcept
    {
        if (!isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto u = normalized();
        if (!u) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto x = u->x;
        const auto y = u->y;
        const auto z = u->z;
        const auto w = u->w;

        static constexpr auto gimbalEpsilon = 1e-12;
        double rx{};
        double ry{};
        double rz{};

        switch (order) {
        case RotationOrder::XYZ: {
            const auto r00 = 1.0 - 2.0 * (y * y + z * z);
            const auto r01 = 2.0 * (x * y + w * z);
            const auto negR02 = -2.0 * (x * z - w * y);
            const auto cosY = std::hypot(r00, r01);

            ry = std::atan2(negR02, cosY);
            if (cosY > gimbalEpsilon) {
                const auto r12 = 2.0 * (y * z + w * x);
                const auto r22 = 1.0 - 2.0 * (x * x + y * y);
                rx = std::atan2(r12, r22);
                rz = std::atan2(r01, r00);
            }
            else {
                const auto r21 = 2.0 * (y * z - w * x);
                const auto r11 = 1.0 - 2.0 * (x * x + z * z);
                rx = std::atan2(-r21, r11);
                rz = 0.0;
            }
            break;
        }
        case RotationOrder::YZX: {
            const auto r11 = 1.0 - 2.0 * (x * x + z * z);
            const auto r12 = 2.0 * (y * z + w * x);
            const auto negR10 = -2.0 * (x * y - w * z);
            const auto cosZ = std::hypot(r11, r12);

            rz = std::atan2(negR10, cosZ);
            if (cosZ > gimbalEpsilon) {
                const auto r20 = 2.0 * (x * z + w * y);
                const auto r00 = 1.0 - 2.0 * (y * y + z * z);
                ry = std::atan2(r20, r00);
                rx = std::atan2(r12, r11);
            }
            else {
                const auto r02 = 2.0 * (x * z - w * y);
                const auto r22 = 1.0 - 2.0 * (x * x + y * y);
                ry = std::atan2(-r02, r22);
                rx = 0.0;
            }
            break;
        }
        case RotationOrder::ZXY: {
            const auto r22 = 1.0 - 2.0 * (x * x + y * y);
            const auto r20 = 2.0 * (x * z + w * y);
            const auto negR21 = -2.0 * (y * z - w * x);
            const auto cosX = std::hypot(r22, r20);

            rx = std::atan2(negR21, cosX);
            if (cosX > gimbalEpsilon) {
                const auto r01 = 2.0 * (x * y + w * z);
                const auto r11 = 1.0 - 2.0 * (x * x + z * z);
                rz = std::atan2(r01, r11);
                ry = std::atan2(r20, r22);
            }
            else {
                const auto r10 = 2.0 * (x * y - w * z);
                const auto r00 = 1.0 - 2.0 * (y * y + z * z);
                rz = std::atan2(-r10, r00);
                ry = 0.0;
            }
            break;
        }
        case RotationOrder::XZY: {
            const auto r00 = 1.0 - 2.0 * (y * y + z * z);
            const auto r02 = 2.0 * (x * z - w * y);
            const auto r01 = 2.0 * (x * y + w * z);
            const auto cosZ = std::hypot(r00, r02);

            rz = std::atan2(r01, cosZ);
            if (cosZ > gimbalEpsilon) {
                const auto r21 = 2.0 * (y * z - w * x);
                const auto r11 = 1.0 - 2.0 * (x * x + z * z);
                rx = std::atan2(-r21, r11);
                ry = std::atan2(-r02, r00);
            }
            else {
                const auto r12 = 2.0 * (y * z + w * x);
                const auto r22 = 1.0 - 2.0 * (x * x + y * y);
                rx = std::atan2(r12, r22);
                ry = 0.0;
            }
            break;
        }
        case RotationOrder::YXZ: {
            const auto r11 = 1.0 - 2.0 * (x * x + z * z);
            const auto r10 = 2.0 * (x * y - w * z);
            const auto r12 = 2.0 * (y * z + w * x);
            const auto cosX = std::hypot(r11, r10);

            rx = std::atan2(r12, cosX);
            if (cosX > gimbalEpsilon) {
                const auto r02 = 2.0 * (x * z - w * y);
                const auto r22 = 1.0 - 2.0 * (x * x + y * y);
                ry = std::atan2(-r02, r22);
                rz = std::atan2(-r10, r11);
            }
            else {
                const auto r20 = 2.0 * (x * z + w * y);
                const auto r00 = 1.0 - 2.0 * (y * y + z * z);
                ry = std::atan2(r20, r00);
                rz = 0.0;
            }
            break;
        }
        case RotationOrder::ZYX: {
            const auto r22 = 1.0 - 2.0 * (x * x + y * y);
            const auto r21 = 2.0 * (y * z - w * x);
            const auto r20 = 2.0 * (x * z + w * y);
            const auto cosY = std::hypot(r22, r21);

            ry = std::atan2(r20, cosY);
            if (cosY > gimbalEpsilon) {
                const auto r10 = 2.0 * (x * y - w * z);
                const auto r00 = 1.0 - 2.0 * (y * y + z * z);
                rz = std::atan2(-r10, r00);
                rx = std::atan2(-r21, r22);
            }
            else {
                const auto r01 = 2.0 * (x * y + w * z);
                const auto r11 = 1.0 - 2.0 * (x * x + z * z);
                rz = std::atan2(r01, r11);
                rx = 0.0;
            }
            break;
        }
        default:
            return std::unexpected{ Status::InvalidArg };
        }

        const EulerAngle result{ rx, ry, rz, order };
        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    bool Quaternion::isFinite() const noexcept {
        return
            std::isfinite(x) &&
            std::isfinite(y) &&
            std::isfinite(z) &&
            std::isfinite(w);
    }

    // Checks whether the quaternion is normalized (has a length of 1.0) within 
    // the specified tolerance. Returns false if any component or the tolerance 
    // is non-finite or negative.
    bool Quaternion::isUnit(const double epsilon) const noexcept {
        if (!isFinite() || !std::isfinite(epsilon) || epsilon < 0.0) {
            return false;
        }

        return std::abs(magnitudeSquared() - 1.0) <= epsilon;
    }

    // Checks whether all four components (x, y, z, w) of two quaternions are 
    // equal within the specified tolerance. Note that q and -q represent the 
    // same 3D orientation but are treated as distinct here.
    bool Quaternion::isNear(const Quaternion& other, const double epsilon) const noexcept {
        if (!isFinite() || !other.isFinite() || !std::isfinite(epsilon) || epsilon < 0.0) {
            return false;
        }

        return
            std::abs(x - other.x) <= epsilon &&
            std::abs(y - other.y) <= epsilon &&
            std::abs(z - other.z) <= epsilon &&
            std::abs(w - other.w) <= epsilon;
    }

    // Checks whether two quaternions represent the same 3D orientation within 
    // the specified tolerance, accounting for double cover (q and -q represent 
    // the identical rotation).
    bool Quaternion::isSameRotation(const Quaternion& other, const double epsilon) const noexcept {
        return isNear(other, epsilon) || isNear(-other, epsilon);
    }

    // Computes the 4D dot product between two quaternions (equals cos(angle/2) 
    // for unit quaternions). Positive values (> 0) indicate the same hemisphere 
    // (short path < 180 deg), zero (== 0) means a 180-degree difference, and 
    // negative values (< 0) indicate opposite hemispheres (long path > 180 deg).
    constexpr double Quaternion::dot(const Quaternion& other) const noexcept {
        return x * other.x + y * other.y + z * other.z + w * other.w;
    }

    // Returns the squared length (norm) of the quaternion without computing 
    // a square root. Useful for fast length comparisons and checking whether 
    // the quaternion is zero or unit-length.
    constexpr double Quaternion::magnitudeSquared() const noexcept {
        return x * x + y * y + z * z + w * w;
    }

    // Returns the 4D Euclidean length (norm) of the quaternion using 
    // overflow-safe hypot calculations. Equals 1.0 for valid unit rotation 
    // quaternions.
    double Quaternion::magnitude() const noexcept {
        return std::hypot(std::hypot(x, y), std::hypot(z, w));
    }

    // Returns the conjugate of the quaternion (-x, -y, -z, w), reversing the 
    // axis of rotation. For unit quaternions, the conjugate equals the inverse 
    // and represents the exact opposite 3D rotation.
    constexpr Quaternion Quaternion::conjugate() const noexcept {
        return Quaternion{ -x, -y, -z, w };
    }

    // Returns the multiplicative inverse of the quaternion (conjugate divided by 
    // squared length), representing the exact opposite 3D rotation. The output 
    // is unit-length only if the input is already unit-length (it does not 
    // normalize non-unit inputs); returns an error on zero length or non-finite 
    // components.
    std::expected<Quaternion, Quaternion::Status> Quaternion::inverse() const noexcept {
        if (!isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto mag = magnitude();
        if (!std::isfinite(mag) || mag == 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto invMag = 1.0 / mag;
        const Quaternion result{
            (-x * invMag) * invMag,
            (-y * invMag) * invMag,
            (-z * invMag) * invMag,
            (w * invMag) * invMag
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    Quaternion::Status Quaternion::normalize() noexcept {
        const auto unit = normalized();
        if (!unit) {
            return unit.error();
        }

        *this = *unit;
        return Status::Success;
    }

    // Returns a unit-length copy of the quaternion (scaled to length 1.0) so it 
    // represents a valid 3D rotation. Returns an error if any component is 
    // non-finite or the quaternion has zero length.
    std::expected<Quaternion, Quaternion::Status> Quaternion::normalized() const noexcept {
        if (!isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto length = magnitude();
        if (!std::isfinite(length) || length == 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto invlength = 1.0 / length;
        const Quaternion result{
            x * invlength,
            y * invlength,
            z * invlength,
            w * invlength
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    // Rotates a 3D vector by this quaternion using the Rodrigues-style vector 
    // formula (v' = v + 2w(u x v) + 2(u x (u x v))). Automatically normalizes the 
    // quaternion first and returns an error if inputs are non-finite or zero-length.
    std::expected<Vector3D, Quaternion::Status> Quaternion::rotate(
        const Vector3D& vec) const noexcept
    {
        if (!isFinite() || !vec.isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto unit = normalized();
        if (!unit) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const Vector3D u{ unit->x, unit->y, unit->z };
        const auto t = u.cross(vec) * 2.0;
        const auto rotated = vec + (t * unit->w) + u.cross(t);

        if (!rotated.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return rotated;
    }

    // Returns the shortest 3D rotation angle (in radians, within [0, pi]) 
    // needed to rotate from q1 to q2. Automatically normalizes both inputs, 
    // treats q and -q as the same orientation, and avoids precision loss at 
    // tiny or 180-degree angles.
    std::expected<double, Quaternion::Status> Quaternion::angleBetween(
        const Quaternion& q1,
        const Quaternion& q2) noexcept
    {
        if (!q1.isFinite() || !q2.isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto u1 = q1.normalized();
        const auto u2 = q2.normalized();
        if (!u1 || !u2) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto difflength = (*u1 - *u2).magnitude();
        const auto sumlength = (*u1 + *u2).magnitude();

        const auto angle =
            4.0 * std::atan2(std::min(difflength, sumlength), std::max(difflength, sumlength));

        if (!std::isfinite(angle)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return angle;
    }

    // Smoothly rotates from q1 to q2 at constant angular speed along the 
    // direct spherical arc (great circle). Values of tParam outside 0.0 - 1.0 
    // are allowed and continue rotating past the endpoints (extrapolation). 
    // When shortestPath is true, takes the shorter arc (< 180 deg); when false, 
    // preserves the input signs to follow the exact hemisphere path.
    std::expected<Quaternion, Quaternion::Status> Quaternion::slerp(
        const Quaternion& q1,
        const Quaternion& q2,
        const double tParam,
        const bool shortestPath) noexcept
    {
        if (!q1.isFinite() || !q2.isFinite() || !std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto u1 = q1.normalized();
        auto u2 = q2.normalized();
        if (!u1 || !u2) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (shortestPath && u1->dot(*u2) < 0.0) {
            *u2 = -(*u2);
        }

        const auto theta = 2.0 * std::atan2((*u1 - *u2).magnitude(), (*u1 + *u2).magnitude());
        const auto sinTheta = std::sin(theta);

        double scale1{};
        double scale2{};

        if (sinTheta < 1e-8) {
            scale1 = 1.0 - tParam;
            scale2 = tParam;
        }
        else {
            scale1 = std::sin((1.0 - tParam) * theta) / sinTheta;
            scale2 = std::sin(tParam * theta) / sinTheta;
        }

        const auto blended = (*u1 * scale1) + (*u2 * scale2);
        const auto result = blended.normalized();
        if (!result) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return *result;
    }

    constexpr bool Quaternion::operator==(const Quaternion& other) const noexcept {
        return
            (x == other.x) &&
            (y == other.y) &&
            (z == other.z) &&
            (w == other.w);
    }

    constexpr bool Quaternion::operator!=(const Quaternion& other) const noexcept {
        return !(*this == other);
    }

    // Performs component-wise addition of two quaternions (x, y, z, w). Note 
    // that the sum does not represent a combined 3D rotation (use operator* 
    // for rotation composition) and is generally not unit-length.
    constexpr Quaternion Quaternion::operator+(const Quaternion& other) const noexcept {
        return Quaternion{ x + other.x, y + other.y, z + other.z, w + other.w };
    }

    // Performs component-wise subtraction of two quaternions (x, y, z, w). Note 
    // that the difference does not represent a relative 3D rotation (use q2 * 
    // q1.inverse() for that) and is generally not unit-length.
    constexpr Quaternion Quaternion::operator-(const Quaternion& other) const noexcept {
        return Quaternion{ x - other.x, y - other.y, z - other.z, w - other.w };
    }

    // Scales all four quaternion components (x, y, z, w) by the given scalar 
    // factor. Does not scale the 3D rotation angle (use slerp for angular 
    // scaling) and produces a non-unit quaternion when scalar != +/-1.
    constexpr Quaternion Quaternion::operator*(const double scalar) const noexcept {
        return Quaternion{ x * scalar, y * scalar, z * scalar, w * scalar };
    }

    // Combines two 3D rotations into one (Hamilton product). When writing 
    // q1 * q2, rotation q2 happens first, and then rotation q1 happens on top 
    // of it (order matters: q1 * q2 != q2 * q1).
    constexpr Quaternion Quaternion::operator*(const Quaternion& other) const noexcept {
        return Quaternion{
            w * other.x + x * other.w + y * other.z - z * other.y,
            w * other.y - x * other.z + y * other.w + z * other.x,
            w * other.z + x * other.y - y * other.x + z * other.w,
            w * other.w - x * other.x - y * other.y - z * other.z
        };
    }

    // Divides all four quaternion components (x, y, z, w) by the given scalar. 
    // Does not divide the 3D rotation angle and generally produces a non-unit 
    // quaternion; returns an error if the scalar is zero or inputs are non-finite.
    std::expected<Quaternion, Quaternion::Status> Quaternion::operator/(
        const double scalar) const noexcept 
    {
        if (!isFinite() || !std::isfinite(scalar)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (scalar == 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto invScalar = 1.0 / scalar;

        const Quaternion result{ 
            x * invScalar,
            y * invScalar,
            z * invScalar,
            w * invScalar
        };

        if (!result.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    // Negates all four quaternion components (-x, -y, -z, -w), flipping it to 
    // the opposite 4D hemisphere. Represents the exact same 3D orientation 
    // (double cover) while changing which side of the sphere is used.
    constexpr Quaternion Quaternion::operator-() const noexcept {
        return Quaternion{ -x, -y, -z, -w };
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

    // Returns the shortest Euclidean distance from the bounding box to the 
    // given 3D point. Returns 0.0 if the point lies inside or on the surface 
    // of the box, and returns an error if the box is invalid or the point is 
    // non-finite.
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