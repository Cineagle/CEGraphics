module;
#include <cassert>

export module Cgr.SphericalCatmullRomSpline;
export import Cgr.Meta;
export import Cgr.Types;
export import std;


export namespace Cgr
{
    // Method parameters are described below before each method definition.

    class SphericalCatmullRomSpline {
    public:
        enum class [[nodiscard]] Status {
            Success,
            InvalidParam,
            InvalidAngle,
            InvalidArg,
            InvalidSpline,
            InvalidCalculation,
            Error
        };

        enum class [[nodiscard]] State { Valid, Invalid, Degenerate };
        enum class [[nodiscard]] Extrapolation { Auto, Manual };
        enum class [[nodiscard]] Boundary { Opened, Closed };
        enum class [[nodiscard]] Duplication { Allow, Disallow };
    public:
        SphericalCatmullRomSpline() noexcept = default;

        explicit SphericalCatmullRomSpline(
            ForwardedAs<std::vector<Quaternion>> auto&& rotations,
            const Boundary boundary = Boundary::Opened,
            const Extrapolation extrapolation = Extrapolation::Auto);
    public:
        Status setRotations(
            ForwardedAs<std::vector<Quaternion>> auto&& rotations,
            const Boundary boundary = Boundary::Opened,
            const Extrapolation extrapolation = Extrapolation::Auto)&;

        [[nodiscard]] State state() const& noexcept;
        [[nodiscard]] bool isValid() const& noexcept;
        [[nodiscard]] bool isDegenerate() const& noexcept;
        [[nodiscard]] bool isInvalid() const& noexcept;
        std::expected<bool, Status> hasDuplicatedRotations() const& noexcept;

        Status pushRotationFront(const Quaternion& rotation)&;
        Status pushRotationBack(const Quaternion& rotation)&;

        Status insertRotationBeforeRotationIndex(const std::size_t rotIndex, const Quaternion& rotation)&;
        Status insertRotationAfterRotationIndex(const std::size_t rotIndex, const Quaternion& rotation)&;

        Status insertRotationAtParameter(
            const double tParam,
            const std::optional<Quaternion>& rotation = std::nullopt)&;

        Status insertRotationAtSegmentIndex(
            const std::size_t segmentIndex,
            const std::optional<Quaternion>& rotation = std::nullopt)&;

        Status replaceRotation(const std::size_t rotIndex, const Quaternion& rotation)&;
        Status removeRotation(const std::size_t rotIndex)&;

        Status reverse()&;

        std::expected<Boundary, Status> boundary() const& noexcept;
        Status setBoundary(const Boundary boundary)&;

        std::expected<std::size_t, Status> rotationsCount(
            const Duplication duplication = Duplication::Disallow) const& noexcept;

        std::expected<std::vector<Quaternion>, Status> rotations(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::span<const Quaternion>, Status> rotationsView(
            const Duplication duplication = Duplication::Disallow) const& noexcept;

        std::expected<std::size_t, Status> rotationIndexByParameter(const double tParam) const&;
        std::expected<std::size_t, Status> rotationIndexByAngle(const double angleRadians) const&;
        std::expected<std::size_t, Status> rotationIndexByAngleRatio(const double ratio) const&;

        std::expected<Quaternion, Status> rotationByRotationsIndex(
            const std::size_t rotIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<Quaternion, Status> rotationByParameter(const double tParam) const&;
        std::expected<Quaternion, Status> rotationByAngle(const double angleRadians) const&;
        std::expected<Quaternion, Status> rotationByAngleRatio(const double ratio) const&;

        std::expected<std::size_t, Status> segmentsCount() const& noexcept;

        std::expected<std::size_t, Status> segmentIndexByParameter(const double tParam) const&;
        std::expected<std::size_t, Status> segmentIndexByAngle(const double angleRadians) const&;
        std::expected<std::size_t, Status> segmentIndexByAngleRatio(const double ratio) const&;

        std::expected<double, Status> parameterByRotationIndex(
            const std::size_t rotIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> parameterByAngle(const double angleRadians) const&;
        std::expected<double, Status> parameterByAngleRatio(const double ratio) const&;

        std::expected<std::vector<double>, Status> params(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<double>, Status> angles(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<double>, Status> anglesRatios(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<ParamAngleRatio>, Status> paramsAnglesRatios(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> totalAngle() const& noexcept;

        std::expected<double, Status> angleByRotationIndex(
            const std::size_t rotIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> angleByParameter(const double tParam) const&;
        std::expected<double, Status> angleByAngleRatio(const double ratio) const&;
        std::expected<double, Status> angleRatioByAngle(const double angleRadians) const&;
    private:
        Status extrapolate(const Boundary boundary, const Extrapolation extrapolation)&;
        Status parameterize()&;
        Status calculateAngle()&;

        std::expected<double, Status> integrateSegmentAngle(
            const std::size_t segmentIndex,
            const double localT) const&;

        std::expected<Vector3D, Status> interpolateAngularVelocity(
            const std::size_t segmentIndex,
            const double globalT) const& noexcept;

        std::expected<Quaternion, Status> interpolate(
            const size_t segmentIndex,
            const double globalT) const&;
    private:
        Boundary boundary_{ Boundary::Opened };
        Extrapolation extrapolation_{ Extrapolation::Auto };
        std::vector<Quaternion> rawRotations_;
        std::vector<Quaternion> rotations_;
        std::vector<bool> rotationsDuplicationFlags_;
        bool hasDuplicatedRotations_{};
        std::vector<double> params_;
        std::vector<double> paramsDuplicated_;
        std::vector<double> angles_;
        std::vector<double> anglesDuplicated_;
        double totalAngle_{};
        std::vector<double> anglesRatios_;
        std::vector<double> anglesRatiosDuplicated_;
        State state_{ State::Invalid };
    };
}

namespace Cgr
{
    SphericalCatmullRomSpline::SphericalCatmullRomSpline(
        ForwardedAs<std::vector<Quaternion>> auto&& rotations,
        const Boundary boundary,
        const Extrapolation extrapolation)
    {
        setRotations(std::forward<decltype(rotations)>(rotations), boundary, extrapolation);
    }

    // Sets the control rotations and builds the centripetal spherical Catmull-Rom spline.
    //
    // Minimum input rotation requirements:
    // - Opened + Auto: at least 2 actual rotations.
    // - Opened + Manual: at least 4 rotations (first and last act as guide/control rotations,
    //   while the inner rotations define the actual spline path).
    // - Closed + Closed (Auto or Manual): at least 3 actual rotations.
    //
    // Normalization, hemisphere alignment & boundary handling:
    // - Input quaternions are automatically normalized and aligned to a continuous
    //   hemisphere chain (flipping signs when dot < 0) to guarantee shortest-arc transitions.
    // - Opened + Auto: automatically extrapolates virtual guide rotations at both ends
    //   by extending the edge great-circle arcs via Slerp.
    // - Opened + Manual: uses the provided first and last rotations as guides. If a guide
    //   matches its adjacent actual rotation, it falls back to automatic Slerp extension
    //   for that end to prevent zero-angle chord division.
    // - Closed: automatically wraps the contour by prepending the last unique rotation and
    //   appending the first two unique rotations as closing and guide rotations, aligned
    //   across the wrap-around seam.
    //
    // Deduplication & degenerate state:
    // - Consecutive duplicate actual rotations are collapsed internally while preserving
    //   parameter and cumulative angle mappings for all input indices.
    // - If all actual rotations collapse into a single unique rotation, the spline enters
    //   the State::Degenerate state (zero total angle, evaluating to that single rotation).
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::setRotations(
        ForwardedAs<std::vector<Quaternion>> auto&& rotations,
        const Boundary boundary,
        const Extrapolation extrapolation)&
    {
        if (boundary != Boundary::Opened && boundary != Boundary::Closed) {
            return Status::InvalidArg;
        }

        if (extrapolation != Extrapolation::Auto && extrapolation != Extrapolation::Manual) {
            return Status::InvalidArg;
        }

        const auto rotationsSize = rotations.size();

        const auto minCountRequired =
            boundary == Boundary::Closed
                ? std::size_t{ 3 }
                : extrapolation == Extrapolation::Auto
                    ? std::size_t{ 2 }
                    : std::size_t{ 4 };

        if (rotationsSize < minCountRequired) {
            return Status::InvalidArg;
        }

        for (const auto& quat : rotations) {
            if (!quat.isFinite() || quat.magnitude() == 0.0) {
                return Status::InvalidArg;
            }
        }

        std::vector<Quaternion> newRawRotations = std::forward<decltype(rotations)>(rotations);

        for (std::size_t i{}; i < newRawRotations.size(); ++i) {
            const auto normalized = newRawRotations[i].normalized();
            if (!normalized) {
                return Status::InvalidCalculation;
            }
            newRawRotations[i] = *normalized;

            if (i > 0 && newRawRotations[i - 1].dot(newRawRotations[i]) < 0.0) {
                newRawRotations[i] = -newRawRotations[i];
            }
        }

        const auto actualView =
            (boundary == Boundary::Closed || extrapolation == Extrapolation::Auto)
            ? (newRawRotations | std::views::drop(0) | std::views::take(rotationsSize))
            : (newRawRotations | std::views::drop(1) | std::views::take(rotationsSize - 2));

        const auto actualViewSize = actualView.size();

        std::vector<bool> duplicationFlags;
        duplicationFlags.reserve(actualViewSize);

        std::vector<Quaternion> uniqueActualRotations;
        uniqueActualRotations.reserve(actualViewSize);

        for (const auto& quat : actualView) {
            if (uniqueActualRotations.empty() || quat != uniqueActualRotations.back()) {
                uniqueActualRotations.push_back(quat);
                duplicationFlags.push_back(false);
            }
            else {
                duplicationFlags.push_back(true);
            }
        }

        if (boundary == Boundary::Closed &&
            uniqueActualRotations.size() > 1 &&
            uniqueActualRotations.front() == uniqueActualRotations.back())
        {
            uniqueActualRotations.pop_back();

            for (auto iter = duplicationFlags.rbegin(); iter != duplicationFlags.rend(); ++iter) {
                if (!*iter) {
                    *iter = true;
                    break;
                }
            }
        }

        state_ = State::Invalid;
        rawRotations_.clear();
        rotations_.clear();
        rotationsDuplicationFlags_ = std::move(duplicationFlags);
        hasDuplicatedRotations_ = (uniqueActualRotations.size() != actualViewSize);
        params_.clear();
        paramsDuplicated_.clear();
        angles_.clear();
        anglesDuplicated_.clear();
        anglesRatios_.clear();
        anglesRatiosDuplicated_.clear();
        totalAngle_ = {};

        const auto uniqueActualRotationsSize = uniqueActualRotations.size();

        if (uniqueActualRotationsSize == 1) {
            const auto& singleRotation = uniqueActualRotations.front();
            const auto flagsCount = rotationsDuplicationFlags_.size();

            rawRotations_ = std::move(newRawRotations);
            rotations_.push_back(singleRotation);
            params_.push_back(0.0);
            paramsDuplicated_.assign(flagsCount, 0.0);
            angles_.push_back(0.0);
            anglesDuplicated_.assign(flagsCount, 0.0);
            anglesRatios_.push_back(0.0);
            anglesRatiosDuplicated_.assign(flagsCount, 0.0);
            totalAngle_ = 0.0;

            boundary_ = boundary;
            extrapolation_ = extrapolation;
            state_ = State::Degenerate;
            return Status::Success;
        }

        if (boundary == Boundary::Closed && uniqueActualRotationsSize < 3) {
            rotationsDuplicationFlags_.clear();
            return Status::InvalidArg;
        }

        if (boundary == Boundary::Opened && extrapolation == Extrapolation::Manual) {
            rotations_.reserve(uniqueActualRotationsSize + 2);
            rotations_.push_back(newRawRotations.front());
            rotations_.insert(rotations_.end(), uniqueActualRotations.begin(), uniqueActualRotations.end());
            rotations_.push_back(newRawRotations.back());
        }
        else {
            rotations_ = std::move(uniqueActualRotations);
            rotations_.reserve(uniqueActualRotationsSize + (boundary == Boundary::Opened ? 2 : 3));
        }

        auto status = extrapolate(boundary, extrapolation);
        if (status != Status::Success) {
            rotations_.clear();
            rotationsDuplicationFlags_.clear();
            return Status::InvalidParam;
        }

        status = parameterize();
        if (status != Status::Success) {
            rotations_.clear();
            rotationsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            return Status::InvalidParam;
        }

        const auto strictlyIncreasing = std::ranges::adjacent_find(
            params_,
            std::greater_equal<>{}) == params_.end();

        if (!strictlyIncreasing ||
            !(params_[params_.size() - 2] > params_[1]))
        {
            rotations_.clear();
            rotationsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            return Status::InvalidParam;
        }

        status = calculateAngle();
        if (status != Status::Success) {
            rotations_.clear();
            rotationsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            angles_.clear();
            anglesDuplicated_.clear();
            anglesRatios_.clear();
            anglesRatiosDuplicated_.clear();
            totalAngle_ = {};
            return Status::InvalidAngle;
        }

        rawRotations_ = std::move(newRawRotations);
        boundary_ = boundary;
        extrapolation_ = extrapolation;
        state_ = State::Valid;
        return Status::Success;
    }

    // Adds or updates the phantom endpoint guide rotations needed to evaluate the 
    // boundary segments according to the given boundary and extrapolation modes, 
    // extending edge great-circle arcs via Slerp or aligning wrapped rotations 
    // across the closed seam.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::extrapolate(
        const Boundary boundary,
        const Extrapolation extrapolation)&
    {
        switch (boundary) {
        case Boundary::Opened:
            switch (extrapolation) {
            case Extrapolation::Auto:
            {
                assert(
                    rotations_.size() >= 2 &&
                    "Opened spline with auto extrapolation must have at least 2 unique rotations.");

                const auto firstControl = Quaternion::slerp(rotations_[1], rotations_.front(), 2.0, false);
                
                const auto lastControl = Quaternion::slerp(
                    rotations_[rotations_.size() - 2],
                    rotations_.back(),
                    2.0,
                    false);

                if (!firstControl ||
                    !lastControl ||
                    !firstControl->isFinite() ||
                    !lastControl->isFinite())
                {
                    return Status::InvalidCalculation;
                }

                rotations_.insert(rotations_.begin(), *firstControl);
                rotations_.push_back(*lastControl);

                return Status::Success;
            }
            case Extrapolation::Manual:
            {
                assert(
                    rotations_.size() >= 4 &&
                    "Opened spline with manual extrapolation must have at least 4 rotations.");

                const auto n = rotations_.size();

                if (rotations_[0] == rotations_[1]) {
                    const auto fallbackFirst = Quaternion::slerp(rotations_[2], rotations_[1], 2.0, false);
                    if (!fallbackFirst || !fallbackFirst->isFinite()) {
                        return Status::InvalidCalculation;
                    }
                    rotations_[0] = *fallbackFirst;
                }

                if (rotations_[n - 1] == rotations_[n - 2]) {
                    const auto fallbackLast = Quaternion::slerp(rotations_[n - 3], rotations_[n - 2], 2.0, false);
                    if (!fallbackLast || !fallbackLast->isFinite()) {
                        return Status::InvalidCalculation;
                    }
                    rotations_[n - 1] = *fallbackLast;
                }

                return Status::Success;
            }
            default:
                return Status::InvalidArg;
            }
        case Boundary::Closed:
        {
            assert(
                rotations_.size() >= 3 &&
                "Closed spline must have at least 3 unique rotations.");

            auto firstControl = rotations_.back();
            if (rotations_.front().dot(firstControl) < 0.0) {
                firstControl = -firstControl;
            }

            auto penultimateControl = rotations_.front();
            if (rotations_.back().dot(penultimateControl) < 0.0) {
                penultimateControl = -penultimateControl;
            }

            auto lastControl = rotations_[1];
            if (penultimateControl.dot(lastControl) < 0.0) {
                lastControl = -lastControl;
            }

            rotations_.insert(rotations_.begin(), firstControl);
            rotations_.push_back(penultimateControl);
            rotations_.push_back(lastControl);

            return Status::Success;
        }
        default:
            return Status::InvalidArg;
        }
    }

    // Computes centripetal knot parameterization (alpha = 0.5, step = sqrt(angle))
    // and normalizes the parameters so the active spline domain (excluding phantom
    // rotations) spans [0.0, 1.0].
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::parameterize()& {
        assert(
            rotations_.size() >= 4 &&
            "Spline must have at least 4 rotations (including phantom rotations)");

        assert(
            params_.empty() &&
            "params_ must be cleared before parameterization");

        params_.reserve(rotations_.size());
        params_.push_back(0.0);

        const auto numRotations = rotations_.size();

        for (std::size_t i{ 1 }; i < numRotations; ++i) {
            const auto angle = Quaternion::angleBetween(rotations_[i - 1], rotations_[i]);
            if (!angle) {
                return Status::InvalidCalculation;
            }

            const auto step = std::sqrt(*angle);
            const auto nextParam = params_.back() + step;

            if (!std::isfinite(nextParam)) {
                return Status::InvalidCalculation;
            }

            params_.push_back(nextParam);
        }

        const auto startAngle = params_[1];
        const auto endAngle = params_[numRotations - 2];
        const auto liveAngle = endAngle - startAngle;

        if (!std::isfinite(liveAngle) || liveAngle <= 0.0) {
            return Status::InvalidCalculation;
        }

        const auto invLiveAngle = 1.0 / liveAngle;
        if (!std::isfinite(invLiveAngle)) {
            return Status::InvalidCalculation;
        }

        for (auto& param : params_) {
            param = (param - startAngle) * invLiveAngle;
        }

        paramsDuplicated_.reserve(rotationsDuplicationFlags_.size());
        auto paramsIter = params_.begin();
        const auto paramsEnd = params_.end();

        for (const auto isDuplicated : rotationsDuplicationFlags_) {
            if (!isDuplicated) {
                ++paramsIter;

                assert(
                    paramsIter != paramsEnd &&
                    "paramsIter reached params_ end");
            }

            paramsDuplicated_.push_back(*paramsIter);
        }

        return Status::Success;
    }

    // Computes the total rotation angle (in radians) of each active segment via 
    // numerical integration and builds prefix-sum tables (angles_ and anglesRatios_) 
    // of cumulative angles and normalized ratios for both unique and duplicated inputs.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::calculateAngle()& {
        assert(
            rotations_.size() >= 4 &&
            "Spline must have at least 4 rotations (including phantom rotations)");

        assert(
            params_.size() == rotations_.size() &&
            "parameterize() must be called before calculateAngle()");

        assert(
            angles_.empty() &&
            "angles_ must be cleared before calculation");

        const auto numSegments = rotations_.size() - 3;

        angles_.reserve(numSegments + 1);
        angles_.push_back(0.0);

        for (std::size_t segmentIndex{ 1 }; segmentIndex <= numSegments; ++segmentIndex) {
            const auto segmentAngle = integrateSegmentAngle(segmentIndex, 1.0);
            if (!segmentAngle) {
                return Status::InvalidCalculation;
            }

            if (!std::isfinite(*segmentAngle) || *segmentAngle <= 0.0) {
                return Status::InvalidCalculation;
            }

            const auto total = angles_.back() + *segmentAngle;
            if (!std::isfinite(total) ||
                total <= angles_.back())
            {
                return Status::InvalidCalculation;
            }

            angles_.push_back(total);
        }

        totalAngle_ = angles_.back();

        const auto angleInverse = 1.0 / totalAngle_;
        anglesRatios_.reserve(angles_.size());
        for (const auto angle : angles_) {
            anglesRatios_.push_back(angle * angleInverse);
        }

        const auto flagsCount = rotationsDuplicationFlags_.size();

        anglesDuplicated_.reserve(flagsCount);
        auto anglesIter = angles_.begin();
        const auto anglesEnd = angles_.end();
        anglesDuplicated_.push_back(*anglesIter);

        anglesRatiosDuplicated_.reserve(flagsCount);
        auto ratiosIter = anglesRatios_.begin();
        const auto ratiosEnd = anglesRatios_.end();
        anglesRatiosDuplicated_.push_back(*ratiosIter);

        for (const auto isDuplicated : rotationsDuplicationFlags_ | std::views::drop(1)) {
            if (!isDuplicated) {
                ++anglesIter;
                ++ratiosIter;

                assert(
                    anglesIter != anglesEnd &&
                    "anglesIter reached angles_ end");

                assert(
                    ratiosIter != ratiosEnd &&
                    "ratiosIter reached anglesRatios_ end");
            }

            anglesDuplicated_.push_back(*anglesIter);
            anglesRatiosDuplicated_.push_back(*ratiosIter);
        }

        return Status::Success;
    }
    
    // Computes the partial cumulative rotation angle (in radians) of a spline 
    // segment over [0.0, localT] using 5-point Gauss-Legendre quadrature.
    std::expected<double, SphericalCatmullRomSpline::Status> 
        SphericalCatmullRomSpline::integrateSegmentAngle(
        const std::size_t segmentIndex,
        const double localT) const&
    {
        assert(
            rotations_.size() >= 4 &&
            params_.size() == rotations_.size() &&
            "Spline rotations and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < rotations_.size() &&
            "segmentIndex is out of valid segment range");

        assert(
            std::isfinite(localT) &&
            localT >= 0.0 &&
            localT <= 1.0 &&
            "localT must be finite and within [0.0, 1.0]");

        static constexpr std::array<double, 5> nodes{
            0.0469100770306680,
            0.2307653449471585,
            0.5000000000000000,
            0.7692346550528415,
            0.9530899229693320
        };

        static constexpr std::array<double, 5> weights{
            0.1184634425280945,
            0.2393143352496832,
            0.2844444444444444,
            0.2393143352496832,
            0.1184634425280945
        };

        if (localT == 0.0) {
            return 0.0;
        }

        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];

        assert(
            std::isfinite(t1) &&
            std::isfinite(t2) &&
            t1 < t2 &&
            "Segment knots must be finite and strictly increasing");

        double integral{};
        const auto count = nodes.size();
        const auto scaledSpan = localT * (t2 - t1);

        for (std::size_t i{}; i < count; ++i) {
            const auto globalT = t1 + scaledSpan * nodes[i];
            if (!std::isfinite(globalT)) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto velocity = interpolateAngularVelocity(segmentIndex, globalT);
            if (!velocity) {
                return std::unexpected{ velocity.error() };
            }

            if (!velocity->isFinite()) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto speed = velocity->magnitude();
            if (!std::isfinite(speed)) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            integral += weights[i] * speed;
            if (!std::isfinite(integral)) {
                return std::unexpected{ Status::InvalidCalculation };
            }
        }

        const auto result = localT * integral;
        if (!std::isfinite(result)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    // Evaluates the 3D angular velocity vector (in radians per unit local segment 
    // parameter) at globalT using central finite differences and the quaternion 
    // kinematic relation (omega = 2 * dq/du * q*).
    std::expected<Vector3D, SphericalCatmullRomSpline::Status> 
        SphericalCatmullRomSpline::interpolateAngularVelocity(
        const std::size_t segmentIndex,
        const double globalT) const& noexcept
    {
        assert(
            rotations_.size() >= 4 &&
            params_.size() == rotations_.size() &&
            "Spline rotations and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < rotations_.size() &&
            "segmentIndex is out of valid segment range");

        assert(std::isfinite(globalT) && "globalT must be finite");

        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];

        assert(
            std::isfinite(t1) &&
            std::isfinite(t2) &&
            t1 < t2 &&
            "Segment knots must be finite and strictly increasing");

        const auto du = t2 - t1;
        if (!std::isfinite(du) || du <= 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double h = 1e-6 * du;
        const double tMinus = std::max(t1, globalT - h);
        const double tPlus = std::min(t2, globalT + h);
        const double dt = tPlus - tMinus;

        if (dt <= 0.0) {
            return Vector3D{ 0.0, 0.0, 0.0 };
        }

        const auto qCenter = interpolate(segmentIndex, globalT);
        const auto qMinus = interpolate(segmentIndex, tMinus);
        const auto qPlus = interpolate(segmentIndex, tPlus);

        if (!qCenter || !qMinus || !qPlus) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto dq = (*qPlus - *qMinus) * (du / dt);
        if (!dq.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto omegaQuat = (dq * qCenter->conjugate()) * 2.0;
        const Vector3D omega{ omegaQuat.x, omegaQuat.y, omegaQuat.z };

        if (!omega.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return omega;
    }
    
    // Evaluates a unit rotation quaternion on the non-uniform spherical Catmull-Rom 
    // spline at globalT using the Barry-Goldman pyramidal recursive spherical linear 
    // interpolation (Slerp) algorithm.
    std::expected<Quaternion, SphericalCatmullRomSpline::Status> 
        SphericalCatmullRomSpline::interpolate(
        const std::size_t segmentIndex,
        const double globalT) const&
    {
        assert(
            rotations_.size() >= 4 &&
            params_.size() == rotations_.size() &&
            "Spline rotations and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < rotations_.size() &&
            "segmentIndex is out of valid segment range");

        assert(std::isfinite(globalT) && "globalT must be finite");

        const auto& q0 = rotations_[segmentIndex - 1];
        const auto& q1 = rotations_[segmentIndex];
        const auto& q2 = rotations_[segmentIndex + 1];
        const auto& q3 = rotations_[segmentIndex + 2];

        const auto t0 = params_[segmentIndex - 1];
        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];
        const auto t3 = params_[segmentIndex + 2];

        const auto a1Div = t1 - t0;
        const auto a2Div = t2 - t1;
        const auto a3Div = t3 - t2;
        const auto b1Div = t2 - t0;
        const auto b2Div = t3 - t1;

        assert(
            std::isfinite(a1Div) && a1Div > 0.0 &&
            std::isfinite(a2Div) && a2Div > 0.0 &&
            std::isfinite(a3Div) && a3Div > 0.0 &&
            std::isfinite(b1Div) && b1Div > 0.0 &&
            std::isfinite(b2Div) && b2Div > 0.0 &&
            "Segment knot intervals must be finite and strictly positive");

        const auto slerpStep = [globalT](
            const Quaternion& a,
            const Quaternion& b,
            const double ta,
            const double span) noexcept -> std::expected<Quaternion, Status>
        {
            const auto res = Quaternion::slerp(a, b, (globalT - ta) / span, false);
            if (!res) {
                return std::unexpected{ Status::InvalidCalculation };
            }
            return *res;
        };

        const auto a1 = slerpStep(q0, q1, t0, a1Div);
        const auto a2 = slerpStep(q1, q2, t1, a2Div);
        const auto a3 = slerpStep(q2, q3, t2, a3Div);
        if (!a1 || !a2 || !a3) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto b1 = slerpStep(*a1, *a2, t0, b1Div);
        const auto b2 = slerpStep(*a2, *a3, t1, b2Div);
        if (!b1 || !b2) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto c = slerpStep(*b1, *b2, t1, a2Div);
        if (!c || !c->isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return *c;
    }

    // Returns the current lifecycle state of the spline (Valid, Degenerate, or Invalid)
    SphericalCatmullRomSpline::State SphericalCatmullRomSpline::state() const& noexcept {
        return state_;
    }

    bool SphericalCatmullRomSpline::isValid() const& noexcept {
        return state_ == State::Valid;
    }

    bool SphericalCatmullRomSpline::isDegenerate() const& noexcept {
        return state_ == State::Degenerate;
    }

    bool SphericalCatmullRomSpline::isInvalid() const& noexcept {
        return state_ == State::Invalid;
    }

    // Returns true if the active control rotations contain consecutive duplicates, 
    // or false otherwise.
    std::expected<bool, SphericalCatmullRomSpline::Status> 
        SphericalCatmullRomSpline::hasDuplicatedRotations() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return hasDuplicatedRotations_;
    }

    // Prepends a non-zero finite rotation quaternion to the start of the active spline 
    // path (preserving the leading guide rotation in Opened + Manual mode) and 
    // rebuilds the spline.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::pushRotationFront(
        const Quaternion& rotation)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!rotation.isFinite() || rotation.magnitude() == 0.0) {
            return Status::InvalidArg;
        }

        auto updated = rawRotations_;

        const auto insertPos =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? updated.begin() + 1
            : updated.begin();

        updated.insert(insertPos, rotation);
        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // Appends a non-zero finite rotation quaternion to the end of the active spline 
    // path (preserving the trailing guide rotation in Opened + Manual mode) and 
    // rebuilds the spline.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::pushRotationBack(
        const Quaternion& rotation)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!rotation.isFinite() || rotation.magnitude() == 0.0) {
            return Status::InvalidArg;
        }

        auto updated = rawRotations_;

        if (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual) {
            updated.insert(updated.end() - 1, rotation);
        }
        else {
            updated.push_back(rotation);
        }

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // rotIndex starts from 0 (in the actual control rotations list, including
    // duplicates) and is clamped to the valid range. Inserts the given non-zero
    // finite rotation immediately before that index.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::insertRotationBeforeRotationIndex(
        const std::size_t rotIndex,
        const Quaternion& rotation)&
    {
        const auto count = rotationsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (!rotation.isFinite() || rotation.magnitude() == 0.0) {
            return Status::InvalidArg;
        }

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex),
            rotation);

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // rotIndex starts from 0 (in the actual control rotations list, including
    // duplicates) and is clamped to the valid range. Inserts the given non-zero
    // finite rotation immediately after that index.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::insertRotationAfterRotationIndex(
        const std::size_t rotIndex,
        const Quaternion& rotation)&
    {
        const auto count = rotationsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (!rotation.isFinite() || rotation.magnitude() == 0.0) {
            return Status::InvalidArg;
        }

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex + 1),
            rotation);

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be 
    // clamped to that range. If the rotation parameter is nullopt, then the rotation will be
    // found at the given tParam and inserted between the rotations that surround the passed
    // tParam. Otherwise, the given non-zero finite rotation will be inserted there. If the spline
    // is in State::Degenerate, the rotation is appended to the end of the active rotations list.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::insertRotationAtParameter(
        const double tParam,
        const std::optional<Quaternion>& rotation)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!std::isfinite(tParam)) {
            return Status::InvalidArg;
        }

        if (rotation && (!rotation->isFinite() || rotation->magnitude() == 0.0)) {
            return Status::InvalidArg;
        }

        Quaternion targetRotation;

        if (rotation) {
            targetRotation = *rotation;
        }
        else {
            const auto paramRotation = rotationByParameter(tParam);
            if (!paramRotation) {
                return paramRotation.error();
            }
            targetRotation = *paramRotation;
        }

        if (state_ == State::Degenerate) {
            return pushRotationBack(targetRotation);
        }

        const auto segmentIndex = segmentIndexByParameter(tParam);
        if (!segmentIndex) {
            return segmentIndex.error();
        }

        const auto targetUniqueNode = *segmentIndex + 1;
        std::size_t uniqueCounter{};
        std::size_t insertActualIndex = rotationsDuplicationFlags_.size();

        for (std::size_t i{}; i < rotationsDuplicationFlags_.size(); ++i) {
            if (!rotationsDuplicationFlags_[i]) {
                if (uniqueCounter == targetUniqueNode) {
                    insertActualIndex = i;
                    break;
                }
                ++uniqueCounter;
            }
        }

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(insertActualIndex),
            targetRotation);

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // segmentIndex starts from 0 and is assumed to be in the valid segment range.
    // A value out of that range will be clamped to that range. If the rotation parameter
    // is nullopt, then the midpoint rotation of the given segment will be evaluated and
    // inserted between its endpoints. Otherwise, the given non-zero finite rotation will be
    // inserted there. If the spline is in State::Degenerate, the rotation is appended to
    // the end of the active rotations list.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::insertRotationAtSegmentIndex(
        const std::size_t segmentIndex,
        const std::optional<Quaternion>& rotation)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (rotation && (!rotation->isFinite() || rotation->magnitude() == 0.0)) {
            return Status::InvalidArg;
        }

        if (state_ == State::Degenerate) {
            const auto targetRotation = rotation.value_or(rotations_.front());
            return pushRotationBack(targetRotation);
        }

        const auto count = segmentsCount();
        if (!count) {
            return count.error();
        }

        const auto clampedSegmentIndex = std::clamp(segmentIndex, std::size_t{ 0 }, *count - 1);
        const auto internalSegmentIndex = clampedSegmentIndex + 1;

        Quaternion targetRotation;

        if (rotation) {
            targetRotation = *rotation;
        }
        else {
            const auto t1 = params_[internalSegmentIndex];
            const auto t2 = params_[internalSegmentIndex + 1];
            const auto halfT = t1 * 0.5 + t2 * 0.5;

            const auto paramRotation = interpolate(internalSegmentIndex, halfT);
            if (!paramRotation) {
                return paramRotation.error();
            }

            targetRotation = *paramRotation;
        }

        const auto targetUniqueNode = clampedSegmentIndex + 1;
        std::size_t uniqueCounter{};
        std::size_t insertActualIndex = rotationsDuplicationFlags_.size();

        for (std::size_t i{}; i < rotationsDuplicationFlags_.size(); ++i) {
            if (!rotationsDuplicationFlags_[i]) {
                if (uniqueCounter == targetUniqueNode) {
                    insertActualIndex = i;
                    break;
                }
                ++uniqueCounter;
            }
        }

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(insertActualIndex),
            targetRotation);

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // rotIndex starts from 0 and is assumed to be in the valid rotation range. A value out of
    // that range will be clamped to that range. The rotation at the given index will be replaced
    // with the passed non-zero finite rotation.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::replaceRotation(
        const std::size_t rotIndex,
        const Quaternion& rotation)&
    {
        const auto count = rotationsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (!rotation.isFinite() || rotation.magnitude() == 0.0) {
            return Status::InvalidArg;
        }

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::size_t{ 1 }
            : std::size_t{ 0 };

        updated[offset + clampedIndex] = rotation;

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // rotIndex starts from 0 and is assumed to be in the valid rotation range.
    // A value out of that range will be clamped to that range. The rotation
    // at the given index will be removed (requires enough remaining rotations
    // to keep the spline valid).
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::removeRotation(
        const std::size_t rotIndex)&
    {
        const auto count = rotationsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        auto updated = rawRotations_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::size_t{ 1 }
            : std::size_t{ 0 };

        updated.erase(updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex));

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // Reverses the order of control rotations (including manual guide
    // rotations if present) and rebuilds the spline.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::reverse()& {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        auto updated = rawRotations_;
        std::ranges::reverse(updated);

        return setRotations(std::move(updated), boundary_, extrapolation_);
    }

    // Returns the current boundary mode (Opened or Closed) of the spline.
    std::expected<SphericalCatmullRomSpline::Boundary, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::boundary() const& noexcept {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return boundary_;
    }

    // Changes the spline boundary mode (Opened or Closed) and rebuilds the spline,
    // adjusting guide rotations automatically when switching to or from Opened + Manual mode.
    SphericalCatmullRomSpline::Status SphericalCatmullRomSpline::setBoundary(
        const Boundary boundary)&
    {
        if (boundary != Boundary::Opened && boundary != Boundary::Closed) {
            return Status::InvalidArg;
        }

        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (boundary == boundary_) {
            return Status::Success;
        }

        std::vector<Quaternion> updated;

        if (boundary_ == Boundary::Opened &&
            extrapolation_ == Extrapolation::Manual &&
            boundary == Boundary::Closed)
        {
            updated.assign(rawRotations_.begin() + 1, rawRotations_.end() - 1);
        }
        else if (boundary_ == Boundary::Closed &&
            extrapolation_ == Extrapolation::Manual &&
            boundary == Boundary::Opened)
        {
            updated.reserve(rawRotations_.size() + 2);
            updated.push_back(rawRotations_.front());
            updated.append_range(rawRotations_);
            updated.push_back(rawRotations_.back());
        }
        else {
            updated = rawRotations_;
        }

        return setRotations(std::move(updated), boundary, extrapolation_);
    }

    // Returns the number of active control rotations (excluding internal phantom guide rotations
    // and the wrap-around closing rotation for closed splines), either including consecutive
    // duplicates (Duplication::Allow) or unique rotations only (Duplication::Disallow).
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationsCount(const Duplication duplication) const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (duplication == Duplication::Allow) {
            return rotationsDuplicationFlags_.size();
        }

        if (state_ == State::Degenerate) {
            return std::size_t{ 1 };
        }

        switch (boundary_) {
        case Boundary::Opened:
            return rotations_.size() - 2;
        case Boundary::Closed:
            return rotations_.size() - 3;
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns a copy of the active control rotations (excluding internal phantom guide rotations
    // and the wrap-around closing rotation for closed splines), either including consecutive 
    // duplicates (Duplication::Allow) or unique rotations only (Duplication::Disallow).
    std::expected<std::vector<Quaternion>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotations(const Duplication duplication) const&
    {
        const auto view = rotationsView(duplication);
        if (!view) {
            return std::unexpected{ view.error() };
        }

        return std::vector<Quaternion>{ view->begin(), view->end() };
    }

    // Returns a non-owning view of the active control rotations (excluding internal
    // phantom guide rotations and the wrap-around closing rotation for closed splines),
    // either including consecutive duplicates (Duplication::Allow) or unique rotations
    // only (Duplication::Disallow). Valid until the spline is next modified.
    std::expected<std::span<const Quaternion>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationsView(const Duplication duplication) const& noexcept
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            if (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual) {
                return std::span<const Quaternion>{ rawRotations_.begin() + 1, rawRotations_.end() - 1 };
            }

            return std::span<const Quaternion>{ rawRotations_ };
        }

        if (state_ == State::Degenerate) {
            return std::span<const Quaternion>{ rotations_ };
        }

        switch (boundary_) {
        case Boundary::Opened:
            return std::span<const Quaternion>{ rotations_.begin() + 1, rotations_.end() - 1 };
        case Boundary::Closed:
            return std::span<const Quaternion>{ rotations_.begin() + 1, rotations_.end() - 2 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the index (starting from 0) of the unique control rotation closest in
    // parameter to the given tParam.
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationIndexByParameter(const double tParam) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return std::size_t{ 0 };
        }

        const auto segmentIndex = segmentIndexByParameter(tParam);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;
        const auto t1 = params_[internalSegmentIndex];
        const auto t2 = params_[internalSegmentIndex + 1];

        const auto half = t1 * 0.5 + t2 * 0.5;
        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        if (clampedT < half) {
            return *segmentIndex;
        }

        const auto nextIndex = *segmentIndex + 1;
        if (boundary_ == Boundary::Closed) {
            const auto uniqueRotationsCount = rotations_.size() - 3;
            return nextIndex % uniqueRotationsCount;
        }

        return nextIndex;
    }

    // angleRadians is assumed to be in the range >= 0.0 (up to total spline angle).
    // A value out of that range will be clamped to that range. Returns the index
    // (starting from 0) of the unique control rotation closest in parameter to the
    // rotation at the given cumulative rotation angle (wraps to 0 at the end of a
    // Closed spline).
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationIndexByAngle(const double angleRadians) const&
    {
        const auto globalT = parameterByAngle(angleRadians);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return rotationIndexByParameter(*globalT);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range
    // will be clamped to that range. Returns the index (starting from 0) of the 
    // unique control rotation closest in parameter to the rotation at the given normalized
    // angle ratio (wraps to 0 at the end of a Closed spline).
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationIndexByAngleRatio(const double ratio) const&
    {
        const auto angle = angleByAngleRatio(ratio);
        if (!angle) {
            return std::unexpected{ angle.error() };
        }

        return rotationIndexByAngle(*angle);
    }

    // rotIndex starts from 0 and is assumed to be in the valid rotation range (either
    // including consecutive duplicates with Duplication::Allow or unique rotations only
    // with Duplication::Disallow). A value out of that range will be clamped to that range.
    // Returns the control rotation at the given index.
    std::expected<Quaternion, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationByRotationsIndex(
            const std::size_t rotIndex,
            const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = rotationsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            const auto offset =
                (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
                ? std::size_t{ 1 }
                : std::size_t{ 0 };

            return rawRotations_[offset + clampedIndex];
        }

        if (state_ == State::Degenerate) {
            return rotations_.front();
        }

        return rotations_[clampedIndex + 1];
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the interpolated unit rotation quaternion on
    // the spline at the given tParam.
    std::expected<Quaternion, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationByParameter(const double tParam) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return rotations_.front();
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        return interpolate(internalSegmentIndex, clampedT);
    }

    // angleRadians is assumed to be in the range >= 0.0 (up to total spline angle).
    // A value out of that range will be clamped to that range. Returns the interpolated
    // unit rotation quaternion on the spline at the given cumulative rotation angle.
    std::expected<Quaternion, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationByAngle(const double angleRadians) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(angleRadians)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return rotations_.front();
        }

        if (angleRadians <= 0.0) {
            return rotations_[1];
        }

        if (angleRadians >= totalAngle_) {
            return rotations_[rotations_.size() - 2];
        }

        const auto globalT = parameterByAngle(angleRadians);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return rotationByParameter(*globalT);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range 
    // will be clamped to that range. Returns the interpolated unit rotation quaternion 
    // on the spline at the given normalized angle ratio.
    std::expected<Quaternion, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::rotationByAngleRatio(const double ratio) const&
    {
        const auto angle = angleByAngleRatio(ratio);
        if (!angle) {
            return std::unexpected{ angle.error() };
        }

        return rotationByAngle(*angle);
    }

    // Returns the number of valid spline segments (excluding internal extrapolated
    // control rotations).
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::segmentsCount() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (state_ == State::Degenerate) {
            return 0;
        }

        return rotations_.size() - 3;
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the index (starting from 0) of the segment
    // containing the given tParam.
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::segmentIndexByParameter(const double tParam) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto lastSegmentIndex = rotations_.size() - 4;
        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        if (clampedT <= 0.0) {
            return std::size_t{ 0 };
        }

        if (clampedT >= 1.0) {
            return lastSegmentIndex;
        }

        const auto activeBegin = params_.begin() + 1;
        const auto activeEnd = params_.end() - 1;
        const auto iter = std::ranges::upper_bound(activeBegin, activeEnd, clampedT);

        const auto index = static_cast<std::size_t>(std::distance(activeBegin, iter) - 1);
        return std::min(index, lastSegmentIndex);
    }

    // angleRadians is assumed to be in the range >= 0.0 (up to total spline angle). A value
    // out of that range will be clamped to that range. Returns the index (starting from 0)
    // of the segment containing the given cumulative rotation angle.
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::segmentIndexByAngle(const double angleRadians) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(angleRadians)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto lastSegmentIndex = rotations_.size() - 4;
        const auto clampedAngle = std::clamp(angleRadians, 0.0, totalAngle_);

        if (clampedAngle <= 0.0) {
            return std::size_t{ 0 };
        }

        if (clampedAngle >= totalAngle_) {
            return lastSegmentIndex;
        }

        const auto iter = std::ranges::upper_bound(angles_, clampedAngle);

        const auto index = static_cast<std::size_t>(
            std::distance(angles_.begin(), iter) - 1);

        return std::min(index, lastSegmentIndex);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range 
    // will be clamped to that range. Returns the index (starting from 0) of the
    // segment containing the given normalized angle ratio. Returns Status::InvalidSpline 
    // if the spline is Invalid or Degenerate.
    std::expected<std::size_t, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::segmentIndexByAngleRatio(const double ratio) const&
    {
        const auto angle = angleByAngleRatio(ratio);
        if (!angle) {
            return std::unexpected{ angle.error() };
        }

        return segmentIndexByAngle(*angle);
    }

    // rotIndex starts from 0 and is assumed to be in the valid rotation range (either
    // including consecutive duplicates with Duplication::Allow or unique rotations only
    // with Duplication::Disallow). A value out of that range will be clamped to that range.
    // Returns the parameter (in the range 0.0 - 1.0) corresponding to the control rotation
    // at the given index.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::parameterByRotationIndex(
            const std::size_t rotIndex,
            const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = rotationsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            return paramsDuplicated_[clampedIndex];
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        return params_[clampedIndex + 1];
    }

    // angleRadians is assumed to be in the range >= 0.0 (up to total spline angle).
    // A value out of that range will be clamped to that range. Returns the parameter
    // (in the range 0.0 - 1.0) corresponding to the given cumulative rotation angle
    // along the spline.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::parameterByAngle(const double angleRadians) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(angleRadians)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto clampedAngle = std::clamp(angleRadians, 0.0, totalAngle_);

        if (clampedAngle <= 0.0) {
            return 0.0;
        }

        if (clampedAngle >= totalAngle_) {
            return 1.0;
        }

        const auto iter = std::ranges::upper_bound(angles_, clampedAngle);
        assert(iter != angles_.begin() && iter != angles_.end());

        const auto anglesIndex = static_cast<std::size_t>(
            std::distance(angles_.begin(), iter) - 1);

        const auto segmentIndex = anglesIndex + 1;
        const auto targetSegmentAngle = clampedAngle - angles_[anglesIndex];

        const auto totalSegmentAngle =
            angles_[anglesIndex + 1] - angles_[anglesIndex];

        if (!std::isfinite(targetSegmentAngle) ||
            !std::isfinite(totalSegmentAngle) ||
            targetSegmentAngle < 0.0 ||
            totalSegmentAngle <= 0.0 ||
            targetSegmentAngle > totalSegmentAngle)
        {
            return std::unexpected{ Status::InvalidAngle };
        }

        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];

        double left{};
        double right{ 1.0 };

        auto localT = std::clamp(targetSegmentAngle / totalSegmentAngle, left, right);

        static constexpr std::size_t maxIterations{ 32 };
        static constexpr auto absoluteTolerance = 1e-9;
        static constexpr auto relativeTolerance = 1e-9;

        const auto tolerance = absoluteTolerance + relativeTolerance * targetSegmentAngle;
        bool converged{};

        for (std::size_t i{}; i < maxIterations; ++i) {
            const auto currentAngle = integrateSegmentAngle(segmentIndex, localT);
            if (!currentAngle ||
                !std::isfinite(*currentAngle) ||
                *currentAngle < 0.0)
            {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto error = *currentAngle - targetSegmentAngle;
            if (std::abs(error) <= tolerance) {
                converged = true;
                break;
            }

            if (error < 0.0) {
                left = localT;
            }
            else {
                right = localT;
            }

            const auto globalT = t1 + localT * (t2 - t1);
            if (!std::isfinite(globalT)) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            auto nextT = std::numeric_limits<double>::quiet_NaN();
            const auto angularVelocity = interpolateAngularVelocity(segmentIndex, globalT);
            if (angularVelocity) {
                const auto angularSpeed = angularVelocity->magnitude();
                if (std::isfinite(angularSpeed) && angularSpeed > 0.0) {
                    nextT = localT - error / angularSpeed;
                }
            }

            if (!std::isfinite(nextT) ||
                nextT <= left ||
                nextT >= right)
            {
                nextT = left * 0.5 + right * 0.5;
            }

            if (nextT == localT) {
                converged = true;
                break;
            }

            localT = nextT;
        }

        if (!converged) {
            const auto finalAngle = integrateSegmentAngle(segmentIndex, localT);
            if (!finalAngle ||
                !std::isfinite(*finalAngle) ||
                *finalAngle < 0.0)
            {
                return std::unexpected{ Status::InvalidCalculation };
            }

            if (std::abs(*finalAngle - targetSegmentAngle) > tolerance) {
                return std::unexpected{ Status::InvalidCalculation };
            }
        }

        const auto globalT = t1 + localT * (t2 - t1);
        if (!std::isfinite(globalT)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(globalT, 0.0, 1.0);
    }
   
    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the parameter (in the range 0.0 - 1.0)
    // corresponding to the given normalized angle ratio along the spline.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::parameterByAngleRatio(const double ratio) const&
    {
        const auto angle = angleByAngleRatio(ratio);
        if (!angle) {
            return std::unexpected{ angle.error() };
        }

        return parameterByAngle(*angle);
    }

    // Returns the normalized knot parameters (in the range 0.0 - 1.0) for the 
    // active control rotations (excluding internal phantom guide rotations and the 
    // wrap-around closing rotation for closed splines), either including 
    // consecutive duplicates (Duplication::Allow) or unique rotations only 
    // (Duplication::Disallow).
    std::expected<std::vector<double>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::params(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            return paramsDuplicated_;
        }

        if (state_ == State::Degenerate) {
            return params_;
        }

        switch (boundary_) {
        case Boundary::Opened:
            return std::vector<double>{ params_.begin() + 1, params_.end() - 1 };
        case Boundary::Closed:
            return std::vector<double>{ params_.begin() + 1, params_.end() - 2 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns the cumulative rotation angles (in radians) from the start of the spline
    // to each active control rotation (excluding internal phantom guide rotations and the
    // wrap-around closing rotation for closed splines), either including consecutive
    // duplicates (Duplication::Allow) or unique rotations only (Duplication::Disallow).
    std::expected<std::vector<double>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::angles(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            return anglesDuplicated_;
        }

        switch (boundary_) {
        case Boundary::Opened:
            return angles_;
        case Boundary::Closed:
            return std::vector<double>{ angles_.begin(), angles_.end() - 1 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns the normalized cumulative rotation-angle ratios (in the range 0.0 - 1.0)
    // for each active control rotation (excluding internal phantom guide rotations and the
    // wrap-around closing rotation for closed splines), either including consecutive
    // duplicates (Duplication::Allow) or unique rotations only (Duplication::Disallow).
    std::expected<std::vector<double>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::anglesRatios(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            return anglesRatiosDuplicated_;
        }

        switch (boundary_) {
        case Boundary::Opened:
            return anglesRatios_;
        case Boundary::Closed:
            return std::vector<double>{ anglesRatios_.begin(), anglesRatios_.end() - 1 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns combined tuples of normalized parameter, cumulative rotation angle,
    // and angle ratio for each active control rotation (excluding internal phantom
    // guide rotations and the wrap-around closing rotation for closed splines), either
    // including consecutive duplicates (Duplication::Allow) or unique rotations only
    // (Duplication::Disallow).
    std::expected<std::vector<ParamAngleRatio>, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::paramsAnglesRatios(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            const auto count = rotationsDuplicationFlags_.size();
            std::vector<ParamAngleRatio> result;
            result.reserve(count);

            for (const auto& [param, angle, ratio] : std::views::zip(
                paramsDuplicated_,
                anglesDuplicated_,
                anglesRatiosDuplicated_))
            {
                result.push_back({ param, angle, ratio });
            }

            return result;
        }

        if (state_ == State::Degenerate) {
            return std::vector<ParamAngleRatio>{ { 0.0, 0.0, 0.0 } };
        }

        const auto count = rotationsCount();
        if (!count) {
            return std::unexpected{ Status::InvalidSpline };
        }

        std::vector<ParamAngleRatio> result;
        result.reserve(*count);

        for (const auto& [param, angle, ratio] : std::views::zip(
            params_ | std::views::drop(1) | std::views::take(*count),
            angles_,
            anglesRatios_))
        {
            result.push_back({ param, angle, ratio });
        }

        return result;
    }

    // Returns the total cumulative rotation angle (in radians) of the spline 
    // (or 0.0 if the spline is in State::Degenerate).
    std::expected<double, SphericalCatmullRomSpline::Status> 
        SphericalCatmullRomSpline::totalAngle() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return totalAngle_;
    }

    // rotIndex starts from 0 and is assumed to be in the valid rotation range (either
    // including consecutive duplicates with Duplication::Allow or unique rotations only
    // with Duplication::Disallow). A value out of that range will be clamped to that range.
    // Returns the cumulative rotation angle (in radians) along the spline from the start
    // to the control rotation at the given index.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::angleByRotationIndex(
            const std::size_t rotIndex,
            const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = rotationsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(rotIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            return anglesDuplicated_[clampedIndex];
        }

        return angles_[clampedIndex];
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the cumulative rotation angle (in radians) along
    // the spline from the start to the given tParam.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::angleByParameter(const double tParam) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        if (clampedT == 0.0) {
            return 0.0;
        }

        if (clampedT == 1.0) {
            return totalAngle_;
        }

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        const auto anglesIndex = *segmentIndex;
        assert(
            anglesIndex < angles_.size() &&
            "anglesIndex is out of angles_ bounds");

        const auto t1 = params_[internalSegmentIndex];
        const auto t2 = params_[internalSegmentIndex + 1];

        const auto span = t2 - t1;
        assert(
            std::isfinite(span) &&
            span > 0.0 &&
            "Segment knot span must be finite and strictly positive");

        const auto localT = std::clamp((clampedT - t1) / span, 0.0, 1.0);
        const auto partialAngle = integrateSegmentAngle(internalSegmentIndex, localT);

        if (!partialAngle ||
            !std::isfinite(*partialAngle) ||
            *partialAngle < 0.0)
        {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto totalAccumulatedAngle = angles_[anglesIndex] + *partialAngle;
        if (!std::isfinite(totalAccumulatedAngle)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(totalAccumulatedAngle, 0.0, totalAngle_);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the cumulative rotation angle (in radians) along
    // the spline corresponding to the given ratio.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::angleByAngleRatio(const double ratio) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(ratio)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto clampedRatio = std::clamp(ratio, 0.0, 1.0);
        const auto angle = clampedRatio * totalAngle_;

        if (!std::isfinite(angle)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return angle;
    }

    // angleRadians is assumed to be in the range >= 0.0 (up to total spline angle).
    // A value out of that range will be clamped to that range. Returns the
    // normalized angle ratio (in the range 0.0 - 1.0) corresponding to the given
    // cumulative rotation angle along the spline.
    std::expected<double, SphericalCatmullRomSpline::Status>
        SphericalCatmullRomSpline::angleRatioByAngle(const double angleRadians) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(angleRadians)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        if (totalAngle_ <= 0.0) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto clampedAngle = std::clamp(angleRadians, 0.0, totalAngle_);
        const auto ratio = clampedAngle / totalAngle_;

        if (!std::isfinite(ratio)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(ratio, 0.0, 1.0);
    }
}