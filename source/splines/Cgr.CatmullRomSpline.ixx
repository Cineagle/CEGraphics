module;
#include <cassert>

export module Cgr.CatmullRomSpline;
export import Cgr.Meta;
export import Cgr.Types;
export import std;


export namespace Cgr
{
    // Method parameters are described below before each method definition.

    class CatmullRomSpline {
    public:
        enum class [[nodiscard]] Status {
            Success,
            InvalidParam,
            InvalidLength,
            InvalidBoundingBox,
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
        CatmullRomSpline() noexcept = default;

        explicit CatmullRomSpline(
            ForwardedAs<std::vector<Point3D>> auto&& points,
            const Boundary boundary = Boundary::Opened,
            const Extrapolation extrapolation = Extrapolation::Auto);
    public:
        Status setPoints(
            ForwardedAs<std::vector<Point3D>> auto&& points,
            const Boundary boundary = Boundary::Opened,
            const Extrapolation extrapolation = Extrapolation::Auto)&;

        [[nodiscard]] State state() const& noexcept;
        [[nodiscard]] bool isValid() const& noexcept;
        [[nodiscard]] bool isDegenerate() const& noexcept;
        [[nodiscard]] bool isInvalid() const& noexcept;
        std::expected<bool, Status> hasDuplicatedPoints() const& noexcept;

        Status pushPointFront(const Point3D& point)&;
        Status pushPointBack(const Point3D& point)&;

        Status insertPointBeforePointIndex(const std::size_t pointIndex, const Point3D& point)&;
        Status insertPointAfterPointIndex(const std::size_t pointIndex, const Point3D& point)&;

        Status insertPointAtParameter(
            const double tParam,
            const std::optional<Point3D>& point = std::nullopt)&;

        Status insertPointAtLength(
            const double length,
            const std::optional<Point3D>& point = std::nullopt)&;

        Status insertPointAtLengthRatio(
            const double ratio,
            const std::optional<Point3D>& point = std::nullopt)&;

        Status insertPointAtClosestPoint(
            const Point3D& targetPoint,
            const std::optional<Point3D>& point = std::nullopt)&;

        Status insertPointAtSegmentIndex(
            const std::size_t segmentIndex,
            const std::optional<Point3D>& point = std::nullopt)&;

        Status replacePoint(const std::size_t pointIndex, const Point3D& point)&;
        Status removePoint(const std::size_t pointIndex)&;

        Status reverse()&;

        std::expected<Boundary, Status> boundary() const& noexcept;
        Status setBoundary(const Boundary boundary)&;

        std::expected<std::size_t, Status> pointsCount(
            const Duplication duplication = Duplication::Disallow) const& noexcept;

        std::expected<std::vector<Point3D>, Status> points(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::span<const Point3D>, Status> pointsView(
            const Duplication duplication = Duplication::Disallow) const& noexcept;

        std::expected<std::vector<BoundingBox3D>, Status> boundingBoxes() const&;
        std::expected<BoundingBox3D, Status> totalBoundingBox() const& noexcept;

        std::expected<BoundingBox3D, Status> segmentBoundingBox(
            const std::size_t segmentIndex) const&;

        std::expected<std::size_t, Status> pointIndexByParameter(const double tParam) const&;
        std::expected<std::size_t, Status> pointIndexByLength(const double length) const&;
        std::expected<std::size_t, Status> pointIndexByLengthRatio(const double ratio) const&;
        std::expected<std::size_t, Status> pointIndexByClosestPoint(const Point3D& targetPoint) const&;

        std::expected<std::vector<ParamPoint>, Status> adaptiveSample(
            const double tolerance,
            const std::optional<CameraLodSettings>& cameraLod = std::nullopt) const&;

        std::expected<Point3D, Status> pointByPointIndex(
            const std::size_t pointIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<Point3D, Status> pointByParameter(const double tParam) const&;
        std::expected<Point3D, Status> pointByLength(const double length) const&;
        std::expected<Point3D, Status> pointByLengthRatio(const double ratio) const&;
        std::expected<ParamPoint, Status> closestPoint(const Point3D& targetPoint) const&;

        std::expected<std::size_t, Status> segmentsCount() const& noexcept;

        std::expected<std::size_t, Status> segmentIndexByParameter(const double tParam) const&;
        std::expected<std::size_t, Status> segmentIndexByLength(const double length) const&;
        std::expected<std::size_t, Status> segmentIndexByLengthRatio(const double ratio) const&;
        std::expected<std::size_t, Status> segmentIndexByClosestPoint(const Point3D& targetPoint) const&;

        std::expected<double, Status> parameterByPointIndex(
            const std::size_t pointIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> parameterByLength(const double length) const&;
        std::expected<double, Status> parameterByLengthRatio(const double ratio) const&;
        std::expected<double, Status> parameterByClosestPoint(const Point3D& targetPoint) const&;

        std::expected<std::vector<double>, Status> params(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<double>, Status> lengths(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<double>, Status> lengthsRatios(
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<std::vector<ParamLengthRatio>, Status> paramsLengthsRatios(
            const Duplication duplication = Duplication::Disallow) const&;
        
        std::expected<double, Status> totalLength() const& noexcept;

        std::expected<double, Status> lengthByPointIndex(
            const std::size_t pointIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> lengthByParameter(const double tParam) const&;
        std::expected<double, Status> lengthByLengthRatio(const double ratio) const&;
        std::expected<double, Status> lengthRatioByLength(const double length) const&;
        std::expected<double, Status> lengthByClosestPoint(const Point3D& targetPoint) const&;
 
        std::expected<Vector3D, Status> tangentByPointIndex(
            const std::size_t pointIndex,
            const bool normalized = true,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<Vector3D, Status> tangentByParameter(
            const double tParam,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> tangentByLength(
            const double length,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> tangentByLengthRatio(
            const double ratio,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> tangentByClosestPoint(
            const Point3D& targetPoint,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> normalByPointIndex(
            const std::size_t pointIndex,
            const bool normalized = true,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<Vector3D, Status> normalByParameter(
            const double tParam,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> normalByLength(
            const double length,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> normalByLengthRatio(
            const double ratio,
            const bool normalized = true) const&;

        std::expected<Vector3D, Status> normalByClosestPoint(
            const Point3D& targetPoint,
            const bool normalized = true) const&;

        std::expected<double, Status> curvatureByPointIndex(
            const std::size_t pointIndex,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<double, Status> curvatureByParameter(const double tParam) const&;
        std::expected<double, Status> curvatureByLength(const double length) const&;
        std::expected<double, Status> curvatureByLengthRatio(const double ratio) const&;
        std::expected<double, Status> curvatureByClosestPoint(const Point3D& targetPoint) const&;

        std::expected<TangentBasis, Status> basisByPointIndex(
            const std::size_t pointIndex,
            const CoordinateSystem system = CoordinateSystem::LeftHanded,
            const Duplication duplication = Duplication::Disallow) const&;

        std::expected<TangentBasis, Status> basisByParameter(
            const double tParam,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;

        std::expected<TangentBasis, Status> basisByLength(
            const double length,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;

        std::expected<TangentBasis, Status> basisByLengthRatio(
            const double ratio,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;

        std::expected<TangentBasis, Status> basisByClosestPoint(
            const Point3D& targetPoint,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;

        std::expected<std::vector<TangentBasisEx>, Status> adaptiveBasisesByParallelTransport(
            const double tolerance,
            const std::optional<CameraLodSettings>& cameraLod = std::nullopt,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;

        std::expected<std::vector<TangentBasisEx>, Status> adaptiveBasisesByWorldUp(
            const double tolerance,
            const std::optional<CameraLodSettings>& cameraLod = std::nullopt,
            const BasisesWorldUpOrientation orientation = BasisesWorldUpOrientation::tParam,
            const std::optional<std::reference_wrapper<const CatmullRomSpline>>& worldUpSpline = std::nullopt,
            const CoordinateSystem system = CoordinateSystem::LeftHanded) const&;
    private:
        Status extrapolate(const Boundary boundary, const Extrapolation extrapolation)&;
        Status parameterize()&;
        Status calculateLength()&;

        std::expected<double, Status> integrateSegmentLength(
            const std::size_t segmentIndex, 
            const double localT) const&;

        std::expected<Vector3D, Status> interpolateDerivative(
            const std::size_t segmentIndex,
            const double globalT) const& noexcept;

        std::expected<Vector3D, Status> interpolateSecondDerivative(
            const std::size_t segmentIndex,
            const double globalT) const& noexcept;

        Status calculateBoundingBoxes()&;

        std::expected<BoundingBox3D, Status> calculateSegmentBoundingBox(
            const std::size_t segmentIndex) const&;

        void calculateTotalBoundingBox()& noexcept;

        void adaptiveSample(
            const std::size_t segmentIndex,
            const Point3D& pA,
            const Point3D& pB,
            const double tA,
            const double tB,
            std::vector<ParamPoint>& points,
            const double tolerance,
            const std::size_t currentDepth) const&;

        [[nodiscard]] double calculateSegmentTolerance(
            const double baseTolerance,
            const BoundingBox3D& segmentBox,
            const CameraLodSettings& cameraLod) const&;

        std::expected<Point3D, Status> interpolate(
            const std::size_t segmentIndex, 
            const double globalT) const&;

        std::expected<std::pair<double, double>, Status> goldenRatioRefinement(
            const std::size_t segmentIndex,
            const Point3D& targetPoint,
            const std::size_t iterations) const&;
    private:
        Boundary boundary_{ Boundary::Opened };
        Extrapolation extrapolation_{ Extrapolation::Auto };
        std::vector<Point3D> rawPoints_;
        std::vector<Point3D> points_;
        std::vector<bool> pointsDuplicationFlags_;
        bool hasDuplicatedPoints_{};
        std::vector<double> params_;
        std::vector<double> paramsDuplicated_;
        std::vector<double> lengths_;
        std::vector<double> lengthsDuplicated_;
        double totalLength_{};
        std::vector<double> lengthsRatios_;
        std::vector<double> lengthsRatiosDuplicated_;
        std::vector<BoundingBox3D> boundingBoxes_;
        BoundingBox3D totalBoundingBox_;
        State state_{ State::Invalid };
    };
}

namespace Cgr
{
    CatmullRomSpline::CatmullRomSpline(
        ForwardedAs<std::vector<Point3D>> auto&& points,
        const Boundary boundary,
        const Extrapolation extrapolation) 
    {
        setPoints(std::forward<decltype(points)>(points), boundary, extrapolation);
    }

    // Sets the control points and builds the centripetal Catmull-Rom spline.
    //
    // Minimum input point requirements:
    // - Opened + Auto: at least 2 actual points.
    // - Opened + Manual: at least 4 points (first and last act as guide/control points,
    //   while the inner points define the actual spline path).
    // - Closed (Auto or Manual): at least 3 actual points.
    //
    // Extrapolation & boundary handling:
    // - Opened + Auto: automatically extrapolates virtual guide points at both ends
    //   by reflecting the edge segments.
    // - Opened + Manual: uses the provided first and last points as guides. If a guide
    //   coincides with its adjacent actual point, it falls back to automatic reflection
    //   for that end to prevent zero-length chord division.
    // - Closed: automatically wraps the contour by prepending the last unique point and
    //   appending the first two unique points as closing and guide points.
    //
    // Deduplication & degenerate state:
    // - Consecutive duplicate actual points are collapsed internally while preserving
    //   parameter and arc-length mappings for all input indices.
    // - If all actual points collapse into a single unique point, the spline enters
    //   the State::Degenerate state (zero total length, evaluating to that single point).
    CatmullRomSpline::Status CatmullRomSpline::setPoints(
        ForwardedAs<std::vector<Point3D>> auto&& points,
        const Boundary boundary,
        const Extrapolation extrapolation)&
    {
        if (boundary != Boundary::Opened && boundary != Boundary::Closed) {
            return Status::InvalidArg;
        }

        if (extrapolation != Extrapolation::Auto && extrapolation != Extrapolation::Manual) {
            return Status::InvalidArg;
        }

        const auto pointsSize = points.size();

        const auto minCountRequired = 
            boundary == Boundary::Closed 
                ? std::size_t{ 3 } 
                : extrapolation == Extrapolation::Auto
                    ? std::size_t{ 2 }
                    : std::size_t{ 4 };

        if (pointsSize < minCountRequired) {
            return Status::InvalidArg;
        }

        for (const auto& point : points) {
            if (!point.isFinite()) {
                return Status::InvalidArg;
            }
        }

        std::vector<Point3D> newRawPoints = std::forward<decltype(points)>(points);

        const auto actualView =
            (boundary == Boundary::Closed || extrapolation == Extrapolation::Auto)
                ? (newRawPoints | std::views::drop(0) | std::views::take(pointsSize))
                : (newRawPoints | std::views::drop(1) | std::views::take(pointsSize - 2));

        const auto actualViewSize = actualView.size();

        std::vector<bool> duplicationFlags;
        duplicationFlags.reserve(actualViewSize);

        std::vector<Point3D> uniqueActualPoints;
        uniqueActualPoints.reserve(actualViewSize);

        for (const auto& point : actualView) {
            if (uniqueActualPoints.empty() || point != uniqueActualPoints.back()) {
                uniqueActualPoints.push_back(point);
                duplicationFlags.push_back(false);
            }
            else {
                duplicationFlags.push_back(true);
            }
        }

        if (boundary == Boundary::Closed &&
            uniqueActualPoints.size() > 1 &&
            uniqueActualPoints.front() == uniqueActualPoints.back())
        {
            uniqueActualPoints.pop_back();

            for (auto iter = duplicationFlags.rbegin(); iter != duplicationFlags.rend(); ++iter) {
                if (!*iter) {
                    *iter = true;
                    break;
                }
            }
        }

        state_ = State::Invalid;
        rawPoints_.clear();
        points_.clear();
        pointsDuplicationFlags_ = std::move(duplicationFlags);
        hasDuplicatedPoints_ = (uniqueActualPoints.size() != actualViewSize);
        params_.clear();
        paramsDuplicated_.clear();
        lengths_.clear();
        lengthsDuplicated_.clear();
        lengthsRatios_.clear();
        lengthsRatiosDuplicated_.clear();
        totalLength_ = {};
        boundingBoxes_.clear();
        totalBoundingBox_ = {};

        const auto uniqueActualPointsSize = uniqueActualPoints.size();

        if (uniqueActualPointsSize == 1) {
            const auto& singlePoint = uniqueActualPoints.front();
            const auto flagsCount = pointsDuplicationFlags_.size();

            rawPoints_ = std::move(newRawPoints);
            points_.push_back(singlePoint);
            params_.push_back(0.0);
            paramsDuplicated_.assign(flagsCount, 0.0);
            lengths_.push_back(0.0);
            lengthsDuplicated_.assign(flagsCount, 0.0);
            lengthsRatios_.push_back(0.0);
            lengthsRatiosDuplicated_.assign(flagsCount, 0.0);
            totalLength_ = 0.0;
            boundingBoxes_.push_back(BoundingBox3D{ .min = singlePoint, .max = singlePoint });
            totalBoundingBox_ = boundingBoxes_.front();
           
            boundary_ = boundary;
            extrapolation_ = extrapolation;
            state_ = State::Degenerate;
            return Status::Success;
        }

        if (boundary == Boundary::Closed && uniqueActualPointsSize < 3) {
            pointsDuplicationFlags_.clear();
            return Status::InvalidArg;
        }

        if (boundary == Boundary::Opened && extrapolation == Extrapolation::Manual) {
            points_.reserve(uniqueActualPointsSize + 2);
            points_.push_back(newRawPoints.front());
            points_.insert(points_.end(), uniqueActualPoints.begin(), uniqueActualPoints.end());
            points_.push_back(newRawPoints.back());
        }
        else {
            points_ = std::move(uniqueActualPoints);
            points_.reserve(uniqueActualPointsSize + (boundary == Boundary::Opened ? 2 : 3));
        }

        auto status = extrapolate(boundary, extrapolation);
        if (status != Status::Success) {
            points_.clear();
            pointsDuplicationFlags_.clear();
            return Status::InvalidParam;
        }

        status = parameterize();
        if (status != Status::Success) {
            points_.clear();
            pointsDuplicationFlags_.clear();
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
            points_.clear();
            pointsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            return Status::InvalidParam;
        }

        status = calculateLength();
        if (status != Status::Success) {
            points_.clear();
            pointsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            lengths_.clear();
            lengthsDuplicated_.clear();
            lengthsRatios_.clear();
            lengthsRatiosDuplicated_.clear();
            totalLength_ = {};
            return Status::InvalidLength;
        }

        status = calculateBoundingBoxes();
        if (status != Status::Success) {
            points_.clear();
            pointsDuplicationFlags_.clear();
            params_.clear();
            paramsDuplicated_.clear();
            lengths_.clear();
            lengthsDuplicated_.clear();
            lengthsRatios_.clear();
            lengthsRatiosDuplicated_.clear();
            totalLength_ = {};
            boundingBoxes_.clear();
            return Status::InvalidBoundingBox;
        }

        calculateTotalBoundingBox();

        rawPoints_ = std::move(newRawPoints);
        boundary_ = boundary;
        extrapolation_ = extrapolation;
        state_ = State::Valid;
        return Status::Success;
    }

    // Adds or updates the phantom endpoint control points needed to evaluate the
    // boundary segments according to the given boundary and extrapolation modes.
    CatmullRomSpline::Status CatmullRomSpline::extrapolate(
        const Boundary boundary,
        const Extrapolation extrapolation)& 
    {
        switch (boundary) {
        case Boundary::Opened:
            switch (extrapolation) {
            case Extrapolation::Auto:
            {
                assert(
                    points_.size() >= 2 &&
                    "Opened spline with auto extrapolation must have at least 2 unique points.");

                const auto firstControl = points_.front() * 2.0 - points_[1];
                const auto lastControl = points_.back() * 2.0 - points_[points_.size() - 2];

                if (!firstControl.isFinite() || !lastControl.isFinite()) {
                    return Status::InvalidCalculation;
                }

                points_.insert(points_.begin(), firstControl);
                points_.push_back(lastControl);

                return Status::Success;
            }
            case Extrapolation::Manual:
            {
                assert(
                    points_.size() >= 4 &&
                    "Opened spline with manual extrapolation must have at least 4 points.");

                const auto n = points_.size();

                if (points_[0] == points_[1]) {
                    points_[0] = points_[1] * 2.0 - points_[2];
                    if (!points_[0].isFinite()) {
                        return Status::InvalidCalculation;
                    }
                }

                if (points_[n - 1] == points_[n - 2]) {
                    points_[n - 1] = points_[n - 2] * 2.0 - points_[n - 3];
                    if (!points_[n - 1].isFinite()) {
                        return Status::InvalidCalculation;
                    }
                }

                return Status::Success;
            }
            default:
                return Status::InvalidArg;
            }
        case Boundary::Closed:
        {
            assert(
                points_.size() >= 3 &&
                "Closed spline must have at least 3 unique points");

            const auto firstControl = points_.back();
            const auto penultimateControl = points_.front();
            const auto lastControl = points_[1];

            points_.insert(points_.begin(), firstControl);
            points_.push_back(penultimateControl);
            points_.push_back(lastControl);

            return Status::Success;
        }
        default:
            return Status::InvalidArg;
        }
    }

    // Computes centripetal knot parameterization (alpha = 0.5, step = sqrt(distance))
    // and normalizes the parameters so the active spline domain (excluding phantom
    // points) spans [0.0, 1.0].
    CatmullRomSpline::Status CatmullRomSpline::parameterize()& {
        assert(
            points_.size() >= 4 && 
            "Spline must have at least 4 points (including phantom points)");

        assert(
            params_.empty() &&
            "params_ must be cleared before parameterization");

        params_.reserve(points_.size());
        params_.push_back(0.0);

        const auto numPoints = points_.size();

        for (std::size_t i{ 1 }; i < numPoints; ++i) {
            const auto step = std::sqrt(points_[i - 1].distanceTo(points_[i]));
            const auto nextParam = params_.back() + step;

            if (!std::isfinite(nextParam)) {
                return Status::InvalidCalculation;
            }

            params_.push_back(nextParam);
        }

        const auto startDistance = params_[1];
        const auto endDistance = params_[numPoints - 2];
        const auto liveDistance = endDistance - startDistance;

        if (!std::isfinite(liveDistance) || liveDistance <= 0.0) {
            return Status::InvalidCalculation;
        }

        const auto invLiveDistance = 1.0 / liveDistance;
        if (!std::isfinite(invLiveDistance)) {
            return Status::InvalidCalculation;
        }

        for (auto& param : params_) {
            param = (param - startDistance) * invLiveDistance;
        }

        paramsDuplicated_.reserve(pointsDuplicationFlags_.size());
        auto paramsIter = params_.begin();
        const auto paramsEnd = params_.end();
   
        for (const auto isDuplicated : pointsDuplicationFlags_) {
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

    // Computes the arc length of each active segment via numerical integration and builds 
    // prefix-sum tables (lengths_ and lengthsRatios_) of cumulative arc lengths and 
    // normalized ratios for both unique and duplicated inputs.
    CatmullRomSpline::Status CatmullRomSpline::calculateLength()& {
        assert(
            points_.size() >= 4 &&
            "Spline must have at least 4 points (including phantom points)");

        assert(
            params_.size() == points_.size() && 
            "parameterize() must be called before calculateLength()");

        assert(
            lengths_.empty() && 
            "lengths_ must be cleared before calculation");

        const auto numSegments = points_.size() - 3;

        lengths_.reserve(numSegments + 1);
        lengths_.push_back(0.0);

        for (std::size_t segmentIndex{ 1 }; segmentIndex <= numSegments; ++segmentIndex) {
            const auto segmentLength = integrateSegmentLength(segmentIndex, 1.0);
            if (!segmentLength) {
                return Status::InvalidCalculation;
            }
            
            if (!std::isfinite(*segmentLength) || *segmentLength <= 0.0) {
                return Status::InvalidCalculation;
            }

            const auto total = lengths_.back() + *segmentLength;
            if (!std::isfinite(total) ||
                total <= lengths_.back())
            {
                return Status::InvalidCalculation;
            }

            lengths_.push_back(total);
        }

        totalLength_ = lengths_.back();

        const auto lengthInverse = 1.0 / totalLength_;
        lengthsRatios_.reserve(lengths_.size());
        for (const auto length : lengths_) {
            lengthsRatios_.push_back(length * lengthInverse);
        }

        const auto flagsCount = pointsDuplicationFlags_.size();

        lengthsDuplicated_.reserve(flagsCount);
        auto lengthsIter = lengths_.begin();
        const auto lengthsEnd = lengths_.end();
        lengthsDuplicated_.push_back(*lengthsIter);

        lengthsRatiosDuplicated_.reserve(flagsCount);
        auto ratiosIter = lengthsRatios_.begin();
        const auto ratiosEnd = lengthsRatios_.end();
        lengthsRatiosDuplicated_.push_back(*ratiosIter);

        for (const auto isDuplicated : pointsDuplicationFlags_ | std::views::drop(1)) {
            if (!isDuplicated) {
                ++lengthsIter;
                ++ratiosIter;

                assert(
                    lengthsIter != lengthsEnd &&
                    "lengthsIter reached lengths_ end");

                assert(
                    ratiosIter != ratiosEnd &&
                    "ratiosIter reached lengthsRatios_ end");
            }

            lengthsDuplicated_.push_back(*lengthsIter);
            lengthsRatiosDuplicated_.push_back(*ratiosIter);
        }

        return Status::Success;
    }

    // Computes the partial arc length of a spline segment over [0.0, localT] using 5-point
    // Gauss-Legendre quadrature.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::integrateSegmentLength(
        const std::size_t segmentIndex,
        const double localT) const&
    {
        assert(
            points_.size() >= 4 && 
            params_.size() == points_.size() && 
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 && 
            segmentIndex + 2 < points_.size() && 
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

            const auto velocity = interpolateDerivative(segmentIndex, globalT);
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

    // Evaluates the first derivative of the non-uniform Catmull-Rom spline with respect to the
    // local segment parameter using the Barry-Goldman pyramidal algorithm.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::interpolateDerivative(
        const std::size_t segmentIndex,
        const double globalT) const& noexcept
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        assert(std::isfinite(globalT) && "globalT must be finite");

        struct ValueDerivative {
            Point3D value;
            Vector3D derivative;
        };

        const auto& p0 = points_[segmentIndex - 1];
        const auto& p1 = points_[segmentIndex];
        const auto& p2 = points_[segmentIndex + 1];
        const auto& p3 = points_[segmentIndex + 2];

        const auto t0 = params_[segmentIndex - 1];
        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];
        const auto t3 = params_[segmentIndex + 2];

        assert(
            std::isfinite(t0) &&
            std::isfinite(t1) &&
            std::isfinite(t2) &&
            std::isfinite(t3) &&
            t0 < t1 &&
            t1 < t2 &&
            t2 < t3 &&
            "Segment knots must be finite and strictly increasing");

        const auto du = t2 - t1;
        if (!std::isfinite(du)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto blendInitial = [&](
            const Point3D& a, 
            const Point3D& b,
            const double ta, 
            const double tb) noexcept -> ValueDerivative 
        {
            const auto denominator = tb - ta;
            const auto wa = (tb - globalT) / denominator;
            const auto wb = (globalT - ta) / denominator;

            return {
                a * wa + b * wb,
                (b - a) * (du / denominator)
            };
        };

        const auto blend = [&](
            const ValueDerivative& a, 
            const ValueDerivative& b,
            const double ta,
            const double tb) noexcept -> ValueDerivative 
        {
            const auto denominator = tb - ta;
            const auto wa = (tb - globalT) / denominator;
            const auto wb = (globalT - ta) / denominator;

            return {
                a.value * wa + b.value * wb,
                a.derivative * wa
                    + b.derivative * wb
                    + (b.value - a.value) * (du / denominator)
            };
        };

        const auto a1 = blendInitial(p0, p1, t0, t1);
        const auto a2 = blendInitial(p1, p2, t1, t2);
        const auto a3 = blendInitial(p2, p3, t2, t3);

        const auto b1 = blend(a1, a2, t0, t2);
        const auto b2 = blend(a2, a3, t1, t3);

        const auto result = blend(b1, b2, t1, t2);

        if (!result.derivative.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }
  
        return result.derivative;
    }

    // Evaluates the second derivative with respect to globalT by converting the non-uniform
    // Catmull-Rom segment into cubic Hermite polynomial form from finite-difference endpoint
    // tangents.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::interpolateSecondDerivative(
        const std::size_t segmentIndex,
        const double globalT) const& noexcept
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        assert(std::isfinite(globalT) && "globalT must be finite");

        const auto& p0 = points_[segmentIndex - 1];
        const auto& p1 = points_[segmentIndex];
        const auto& p2 = points_[segmentIndex + 1];
        const auto& p3 = points_[segmentIndex + 2];

        const auto t0 = params_[segmentIndex - 1];
        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];
        const auto t3 = params_[segmentIndex + 2];

        const auto dt1 = t1 - t0;
        const auto dt2 = t2 - t1;
        const auto dt3 = t3 - t2;
        const auto dt20 = t2 - t0;
        const auto dt31 = t3 - t1;

        assert(
            std::isfinite(dt1) && dt1 > 0.0 &&
            std::isfinite(dt2) && dt2 > 0.0 &&
            std::isfinite(dt3) && dt3 > 0.0 &&
            std::isfinite(dt20) && dt20 > 0.0 &&
            std::isfinite(dt31) && dt31 > 0.0 &&
            "Segment knot intervals must be finite and strictly positive");

        const auto chord01 = (p1 - p0) / dt1;
        const auto chord12 = (p2 - p1) / dt2;
        const auto chord23 = (p3 - p2) / dt3;
        const auto chord02 = (p2 - p0) / dt20;
        const auto chord13 = (p3 - p1) / dt31;

        if (!chord01 || !chord12 || !chord23 || !chord02 || !chord13) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto v1 = *chord01 - *chord02 + *chord12;
        const auto v2 = *chord12 - *chord13 + *chord23;

        const auto m1 = v1 * dt2;
        const auto m2 = v2 * dt2;

        const auto u = (globalT - t1) / dt2;

        const auto a3 = (p1 * 2.0) - (p2 * 2.0) + m1 + m2; 
        const auto a2 = (p1 * -3.0) + (p2 * 3.0) - (m1 * 2.0) - m2;

        const auto localSecondDerivative = (a3 * (6.0 * u)) + (a2 * 2.0);

        const auto firstDiv = localSecondDerivative / dt2;
        if (!firstDiv) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto result = *firstDiv / dt2;
        if (!result) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return *result;
    }

    // Computes and stores the axis-aligned bounding box (AABB) for each active spline segment
    // (excluding internal phantom segments).
    CatmullRomSpline::Status CatmullRomSpline::calculateBoundingBoxes()& {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            boundingBoxes_.empty() &&
            "boundingBoxes_ must be cleared before calculation");
        
        const auto segmentsCount = points_.size() - 3;

        for (std::size_t i{ 1 }; i <= segmentsCount; ++i) {
            const auto box = calculateSegmentBoundingBox(i);
            if (!box) {
                return box.error();
            }

            if (!box->isValid()) {
                return Status::InvalidCalculation;
            }

            boundingBoxes_.push_back(*box);
        }

        return Status::Success;
    }

    // Computes the exact axis-aligned bounding box (AABB) of a segment.
    std::expected<BoundingBox3D, CatmullRomSpline::Status> CatmullRomSpline::calculateSegmentBoundingBox(
        const std::size_t segmentIndex) const&
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        const auto& p0 = points_[segmentIndex - 1];
        const auto& p1 = points_[segmentIndex];
        const auto& p2 = points_[segmentIndex + 1];
        const auto& p3 = points_[segmentIndex + 2];

        const auto t0 = params_[segmentIndex - 1];
        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];
        const auto t3 = params_[segmentIndex + 2];

        const auto dt1 = t1 - t0;
        const auto dt2 = t2 - t1;
        const auto dt3 = t3 - t2;
        const auto dt20 = t2 - t0;
        const auto dt31 = t3 - t1;

        assert(
            std::isfinite(dt1) && dt1 > 0.0 &&
            std::isfinite(dt2) && dt2 > 0.0 &&
            std::isfinite(dt3) && dt3 > 0.0 &&
            std::isfinite(dt20) && dt20 > 0.0 &&
            std::isfinite(dt31) && dt31 > 0.0 &&
            "Segment knot intervals must be finite and strictly positive");

        const auto chord01 = (p1 - p0) / dt1;
        const auto chord12 = (p2 - p1) / dt2;
        const auto chord23 = (p3 - p2) / dt3;
        const auto chord02 = (p2 - p0) / dt20;
        const auto chord13 = (p3 - p1) / dt31;

        if (!chord01 || !chord12 || !chord23 || !chord02 || !chord13) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto v1 = *chord01 - *chord02 + *chord12;
        const auto v2 = *chord12 - *chord13 + *chord23;

        const auto m1 = v1 * dt2;
        const auto m2 = v2 * dt2;

        const auto a3 = (p1 * 2.0) - (p2 * 2.0) + m1 + m2;
        const auto a2 = (p1 * -3.0) + (p2 * 3.0) - (m1 * 2.0) - m2;
        const auto a1 = m1;
        const auto a0 = p1;

        const auto checkAxisExtremums = [&](
            const double cv3, 
            const double cv2,
            const double cv1, 
            const double cv0, 
            double& axisMin, 
            double& axisMax) -> bool
        {
            const auto A = 3.0 * cv3;
            const auto B = 2.0 * cv2;
            const auto C = cv1;

            if (!std::isfinite(A) || !std::isfinite(B) || !std::isfinite(C)) {
                return false;
            }

            if (std::abs(A) < 1e-9) {
                if (std::abs(B) > 1e-9) {
                    const auto u = -C / B;
                    if (u > 0.0 && u < 1.0) {
                        const auto p = (cv2 * u + cv1) * u + cv0;
                        axisMin = std::min(axisMin, p);
                        axisMax = std::max(axisMax, p);
                    }
                }
                return true;
            }

            const auto discriminant = B * B - 4.0 * A * C;
            if (!std::isfinite(discriminant)) {
                return false;
            }

            if (discriminant >= 0.0) {
                const auto sqrtD = std::sqrt(discriminant);
                const auto inv2A = 0.5 / A;
                const auto u1 = (-B + sqrtD) * inv2A;
                const auto u2 = (-B - sqrtD) * inv2A;

                if (u1 > 0.0 && u1 < 1.0) {
                    const auto p = ((cv3 * u1 + cv2) * u1 + cv1) * u1 + cv0;
                    axisMin = std::min(axisMin, p);
                    axisMax = std::max(axisMax, p);
                }

                if (u2 > 0.0 && u2 < 1.0) {
                    const auto p = ((cv3 * u2 + cv2) * u2 + cv1) * u2 + cv0;
                    axisMin = std::min(axisMin, p);
                    axisMax = std::max(axisMax, p);
                }
            }

            return true;
        };

        auto minX = std::min(p1.x, p2.x);
        auto maxX = std::max(p1.x, p2.x);

        auto minY = std::min(p1.y, p2.y);
        auto maxY = std::max(p1.y, p2.y);

        auto minZ = std::min(p1.z, p2.z);
        auto maxZ = std::max(p1.z, p2.z);

        if (!checkAxisExtremums(a3.x, a2.x, a1.x, a0.x, minX, maxX) ||
            !checkAxisExtremums(a3.y, a2.y, a1.y, a0.y, minY, maxY) ||
            !checkAxisExtremums(a3.z, a2.z, a1.z, a0.z, minZ, maxZ))
        {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const BoundingBox3D result{
            .min{ minX, minY, minZ },
            .max{ maxX, maxY, maxZ }
        };

        if (!result.isValid()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return result;
    }

    // Computes the overall axis-aligned bounding box (AABB) enclosing all segment bounding boxes.
    void CatmullRomSpline::calculateTotalBoundingBox()& noexcept {
        assert(
            !boundingBoxes_.empty() &&
            "boundingBoxes_ must not be empty before calculating total bounding box");

        auto minX = std::numeric_limits<double>::max();
        auto minY = minX;
        auto minZ = minX;

        auto maxX = std::numeric_limits<double>::lowest();
        auto maxY = maxX;
        auto maxZ = maxX;

        for (const auto& box : boundingBoxes_) {
            assert(box.isValid() && "Segment bounding box must be valid");

            minX = std::min(minX, box.min.x);
            minY = std::min(minY, box.min.y);
            minZ = std::min(minZ, box.min.z);

            maxX = std::max(maxX, box.max.x);
            maxY = std::max(maxY, box.max.y);
            maxZ = std::max(maxZ, box.max.z);
        }

        totalBoundingBox_ = BoundingBox3D{
            .min{ minX, minY, minZ },
            .max{ maxX, maxY, maxZ }
        };

        assert(totalBoundingBox_.isValid() && "Total bounding box must be valid");
    }

    // Returns the current lifecycle state of the spline (Valid, Degenerate, or Invalid)
    CatmullRomSpline::State CatmullRomSpline::state() const& noexcept {
        return state_;
    }

    bool CatmullRomSpline::isValid() const& noexcept {
        return state_ == State::Valid;
    }

    bool CatmullRomSpline::isDegenerate() const& noexcept {
        return state_ == State::Degenerate;
    }

    bool CatmullRomSpline::isInvalid() const& noexcept {
        return state_ == State::Invalid;
    }

    // Returns true if the active control points contain consecutive duplicates, 
    // or false otherwise.
    std::expected<bool, CatmullRomSpline::Status>
        CatmullRomSpline::hasDuplicatedPoints() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return hasDuplicatedPoints_;
    }

    // Prepends a finite 3D control point to the start of the active spline path 
    // (preserving the leading guide point in Opened + Manual mode) and 
    // rebuilds the spline.
    CatmullRomSpline::Status CatmullRomSpline::pushPointFront(const Point3D& point)& {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!point.isFinite()) {
            return Status::InvalidArg;
        }

        auto updated = rawPoints_;

        const auto insertPos =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? updated.begin() + 1
            : updated.begin();

        updated.insert(insertPos, point);
        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // Appends a finite 3D control point to the end of the active spline path 
    // (preserving the trailing guide point in Opened + Manual mode) and 
    // rebuilds the spline.
    CatmullRomSpline::Status CatmullRomSpline::pushPointBack(const Point3D& point)& {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!point.isFinite()) {
            return Status::InvalidArg;
        }

        auto updated = rawPoints_;

        if (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual) {
            updated.insert(updated.end() - 1, point);
        }
        else {
            updated.push_back(point);
        }

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // pointIndex starts from 0 (in the actual control points list, including
    // duplicates) and is clamped to the valid range. Inserts the given finite
    // point immediately before that index.
    CatmullRomSpline::Status CatmullRomSpline::insertPointBeforePointIndex(
        const std::size_t pointIndex, 
        const Point3D& point)&
    {
        const auto count = pointsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (!point.isFinite()) {
            return Status::InvalidArg;
        }

        auto updated = rawPoints_;

        const auto offset = 
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex),
            point);

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // pointIndex starts from 0 (in the actual control points list, including
    // duplicates) and is clamped to the valid range. Inserts the given finite
    // point immediately after that index.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAfterPointIndex(
        const std::size_t pointIndex,
        const Point3D& point)&
    {
        const auto count = pointsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (!point.isFinite()) {
            return Status::InvalidArg;
        }

        auto updated = rawPoints_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex + 1),
            point);

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be 
    // clamped to that range. If the point parameter is nullopt, then the point will be
    // found at the given tParam and inserted between the points that surround the passed
    // tParam. Otherwise, the given point will be inserted there. If the spline is in
    // State::Degenerate, the point is appended to the end of the active points list.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAtParameter(
        const double tParam, 
        const std::optional<Point3D>& point)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (!std::isfinite(tParam)) {
            return Status::InvalidArg;
        }

        if (point && !point->isFinite()) {
            return Status::InvalidArg;
        }

        Point3D targetPoint;

        if (point) {
            targetPoint = *point;
        }
        else {
            const auto paramPoint = pointByParameter(tParam);
            if (!paramPoint) {
                return paramPoint.error();
            }
            targetPoint = *paramPoint;
        }

        if (state_ == State::Degenerate) {
            return pushPointBack(targetPoint);
        }

        const auto segmentIndex = segmentIndexByParameter(tParam);
        if (!segmentIndex) {
            return segmentIndex.error();
        }

        const auto targetUniqueNode = *segmentIndex + 1;
        std::size_t uniqueCounter{};
        std::size_t insertActualIndex = pointsDuplicationFlags_.size();

        for (std::size_t i{}; i < pointsDuplicationFlags_.size(); ++i) {
            if (!pointsDuplicationFlags_[i]) {
                if (uniqueCounter == targetUniqueNode) {
                    insertActualIndex = i;
                    break;
                }
                ++uniqueCounter;
            }
        }

        auto updated = rawPoints_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(insertActualIndex),
            targetPoint);

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). 
    // A value out of that range will be clamped to that range. If the point 
    // parameter is nullopt, then the point will be found at the given length and 
    // inserted between the points that surround the passed length. 
    // Otherwise, the given point will be inserted there. If the spline is in
    // State::Degenerate, the point is appended to the end of the active points list.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAtLength(
        const double length, 
        const std::optional<Point3D>& point)&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return globalT.error();
        }

        return insertPointAtParameter(*globalT, point);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. 
    // A value out of that range will be clamped to that range. If the point 
    // parameter is nullopt, then the point will be found at the given ratio and 
    // inserted between the points that surround the passed ratio. 
    // Otherwise, the given point will be inserted there. If the spline is in
    // State::Degenerate, the point is appended to the end of the active points list.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAtLengthRatio(
        const double ratio, 
        const std::optional<Point3D>& point)&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return length.error();
        }

        return insertPointAtLength(*length, point);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point
    // on the spline. If the point parameter is nullopt, then that closest point on
    // the spline will be inserted between the points that surround it. Otherwise,
    // the given point will be inserted there. If the spline is in State::Degenerate,
    // the point is appended to the end of the active points list.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAtClosestPoint(
        const Point3D& targetPoint, 
        const std::optional<Point3D>& point)&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return globalT.error();
        }

        return insertPointAtParameter(*globalT, point);
    }

    // segmentIndex starts from 0 and is assumed to be in the valid segment range.
    // A value out of that range will be clamped to that range. If the point parameter
    // is nullopt, then the midpoint of the given segment will be found and inserted
    // between its endpoints. Otherwise, the given point will be inserted there. If
    // the spline is in State::Degenerate, the point is appended to the end of the
    // active points list.
    CatmullRomSpline::Status CatmullRomSpline::insertPointAtSegmentIndex(
        const std::size_t segmentIndex,
        const std::optional<Point3D>& point)&
    {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (point && !point->isFinite()) {
            return Status::InvalidArg;
        }

        if (state_ == State::Degenerate) {
            const auto targetPoint = point.value_or(points_.front());
            return pushPointBack(targetPoint);
        }

        const auto count = segmentsCount();
        if (!count) {
            return count.error();
        }

        const auto clampedSegmentIndex = std::clamp(segmentIndex, std::size_t{ 0 }, *count - 1);
        const auto internalSegmentIndex = clampedSegmentIndex + 1;

        Point3D targetPoint;

        if (point) {
            targetPoint = *point;
        }
        else {
            const auto t1 = params_[internalSegmentIndex];
            const auto t2 = params_[internalSegmentIndex + 1];
            const auto halfT = t1 * 0.5 + t2 * 0.5;

            const auto paramPoint = interpolate(internalSegmentIndex, halfT);
            if (!paramPoint) {
                return paramPoint.error();
            }

            targetPoint = *paramPoint;
        }

        const auto targetUniqueNode = clampedSegmentIndex + 1;
        std::size_t uniqueCounter{};
        std::size_t insertActualIndex = pointsDuplicationFlags_.size();

        for (std::size_t i{}; i < pointsDuplicationFlags_.size(); ++i) {
            if (!pointsDuplicationFlags_[i]) {
                if (uniqueCounter == targetUniqueNode) {
                    insertActualIndex = i;
                    break;
                }
                ++uniqueCounter;
            }
        }

        auto updated = rawPoints_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::ptrdiff_t{ 1 }
            : std::ptrdiff_t{ 0 };

        updated.insert(
            updated.begin() + offset + static_cast<std::ptrdiff_t>(insertActualIndex),
            targetPoint);

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range. A value out of
    // that range will be clamped to that range. The point at the given index will be replaced
    // with the passed point.
    CatmullRomSpline::Status CatmullRomSpline::replacePoint(
        const std::size_t pointIndex,
        const Point3D& point)&
    {
        const auto count = pointsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (!point.isFinite()) {
            return Status::InvalidArg;
        }

        auto updated = rawPoints_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::size_t{ 1 }
            : std::size_t{ 0 };

        updated[offset + clampedIndex] = point;

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range.
    // A value out of that range will be clamped to that range. The point
    // at the given index will be removed (requires enough remaining points
    // to keep the spline valid).
    CatmullRomSpline::Status CatmullRomSpline::removePoint(const std::size_t pointIndex)& {
        const auto count = pointsCount(Duplication::Allow);
        if (!count) {
            return count.error();
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        auto updated = rawPoints_;

        const auto offset =
            (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
            ? std::size_t{ 1 }
            : std::size_t{ 0 };

        updated.erase(updated.begin() + offset + static_cast<std::ptrdiff_t>(clampedIndex));

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // Reverses the order of control points (including manual guide
    // points if present) and rebuilds the spline.
    CatmullRomSpline::Status CatmullRomSpline::reverse()& {
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }
        
        auto updated = rawPoints_;
        std::ranges::reverse(updated);

        return setPoints(std::move(updated), boundary_, extrapolation_);
    }

    // Returns the current boundary mode (Opened or Closed) of the spline.
    std::expected<CatmullRomSpline::Boundary, CatmullRomSpline::Status> 
        CatmullRomSpline::boundary() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return boundary_;
    }

    // Changes the spline boundary mode (Opened or Closed) and rebuilds the spline, 
    // adjusting guide points automatically when switching to or from Opened + Manual mode.
    CatmullRomSpline::Status CatmullRomSpline::setBoundary(const Boundary boundary)& {
        if (boundary != Boundary::Opened && boundary != Boundary::Closed) {
            return Status::InvalidArg;
        }
        
        if (state_ == State::Invalid) {
            return Status::InvalidSpline;
        }

        if (boundary == boundary_) {
            return Status::Success;
        }

        std::vector<Point3D> updated;

        if (boundary_ == Boundary::Opened &&
            extrapolation_ == Extrapolation::Manual &&
            boundary == Boundary::Closed)
        {
            updated.assign(rawPoints_.begin() + 1, rawPoints_.end() - 1);
        }
        else if (boundary_ == Boundary::Closed &&
            extrapolation_ == Extrapolation::Manual &&
            boundary == Boundary::Opened)
        {
            updated.reserve(rawPoints_.size() + 2);
            updated.push_back(rawPoints_.front());
            updated.append_range(rawPoints_);
            updated.push_back(rawPoints_.back());
        }
        else {
            updated = rawPoints_;
        }

        return setPoints(std::move(updated), boundary, extrapolation_);
    }

    // Returns the number of active control points (excluding internal phantom guide points
    // and the wrap-around closing point for closed splines), either including consecutive
    // duplicates (Duplication::Allow) or unique points only (Duplication::Disallow).
    std::expected<std::size_t, CatmullRomSpline::Status> 
        CatmullRomSpline::pointsCount(const Duplication duplication) const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (duplication == Duplication::Allow) {
            return pointsDuplicationFlags_.size();
        }

        if (state_ == State::Degenerate) {
            return std::size_t{ 1 };
        }

        switch (boundary_) {
        case Boundary::Opened:
            return points_.size() - 2;
        case Boundary::Closed:
            return points_.size() - 3;
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns a copy of the active control points (excluding internal phantom guide points
    // and the wrap-around closing point for closed splines), either including consecutive 
    // duplicates (Duplication::Allow) or unique points only (Duplication::Disallow).
    std::expected<std::vector<Point3D>, CatmullRomSpline::Status>
        CatmullRomSpline::points(const Duplication duplication) const&
    {
        const auto view = pointsView(duplication);
        if (!view) {
            return std::unexpected{ view.error() };
        }

        return std::vector<Point3D>{ view->begin(), view->end() };
    }

    // Returns a non-owning view of the active control points (excluding internal
    // phantom guide points and the  wrap-around closing point for closed splines),
    // either including consecutive duplicates (Duplication::Allow) or unique points
    // only (Duplication::Disallow). Valid until the spline is next modified.
    std::expected<std::span<const Point3D>, CatmullRomSpline::Status>
        CatmullRomSpline::pointsView(const Duplication duplication) const& noexcept
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            if (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual) {
                return std::span<const Point3D>{ rawPoints_.begin() + 1, rawPoints_.end() - 1 };
            }

            return std::span<const Point3D>{ rawPoints_ };
        }

        if (state_ == State::Degenerate) {
            return std::span<const Point3D>{ points_ };
        }

        switch (boundary_) {
        case Boundary::Opened:
            return std::span<const Point3D>{ points_.begin() + 1, points_.end() - 1 };
        case Boundary::Closed:
            return std::span<const Point3D>{ points_.begin() + 1, points_.end() - 2 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns a copy of the axis-aligned bounding boxes (AABBs) for all active spline segments
    // (or a single point-sized bounding box if the spline is in State::Degenerate).
    std::expected<std::vector<BoundingBox3D>, CatmullRomSpline::Status> 
        CatmullRomSpline::boundingBoxes() const& 
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return boundingBoxes_;
    }

    // Returns the overall axis-aligned bounding box (AABB) enclosing the entire spline
    // (or a single point-sized bounding box if the spline is in State::Degenerate).
    std::expected<BoundingBox3D, CatmullRomSpline::Status> 
        CatmullRomSpline::totalBoundingBox() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return totalBoundingBox_;
    }

    // segmentIndex starts from 0 and is assumed to be in the valid segment range. A value out of
    // that range will be clamped to that range. Returns the bounding box of the segment at the given index.
    std::expected<BoundingBox3D, CatmullRomSpline::Status> CatmullRomSpline::segmentBoundingBox(
        const std::size_t segmentIndex) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto clampedIndex = 
            std::clamp(segmentIndex, std::size_t{ 0 }, boundingBoxes_.size() - 1);

        return boundingBoxes_[clampedIndex];
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the index (starting from 0) of the unique control point closest in
    // parameter to the given tParam.
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::pointIndexByParameter(
        const double tParam) const&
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
            const auto uniquePointsCount = points_.size() - 3;
            return nextIndex % uniquePointsCount;
        }

        return nextIndex;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). 
    // A value out of that range will be clamped to that range. Returns the index
    // (starting from 0) of the unique control point closest in parameter to the
    // point at the given arc length (wraps to 0 at the end of a Closed spline).
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::pointIndexByLength(
        const double length) const&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return pointIndexByParameter(*globalT);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range
    // will be clamped to that range. Returns the index (starting from 0) of the 
    // unique control point closest in parameter to the point at the given normalized
    // length ratio (wraps to 0 at the end of a Closed spline).
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::pointIndexByLengthRatio(
        const double ratio) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return pointIndexByLength(*length);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the index (starting from 0) of the unique control point closest in parameter to that
    // closest point on the spline (wraps to 0 at the end of a Closed spline).
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::pointIndexByClosestPoint(
        const Point3D& targetPoint) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return pointIndexByParameter(*globalT);
    }

    // tolerance must be > 0.0 (values below 1e-6 will be clamped to 1e-6) and defines the maximum
    // allowed approximation error. If cameraLod is provided, its fields must be valid (finite cameraPos,
    // referenceDistance > 0.0, 0.0 <= minDistance <= maxDistance) to scale tolerance per segment by distance.
    std::expected<std::vector<ParamPoint>, CatmullRomSpline::Status> CatmullRomSpline::adaptiveSample(
        const double tolerance,
        const std::optional<CameraLodSettings>& cameraLod) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tolerance) || tolerance <= 0.0) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (cameraLod) {
            const auto& lod = *cameraLod;
            if (!lod.cameraPos.isFinite() ||
                !std::isfinite(lod.referenceDistance) || lod.referenceDistance <= 0.0 ||
                !std::isfinite(lod.minDistance) || lod.minDistance < 0.0 ||
                !std::isfinite(lod.maxDistance) || lod.minDistance > lod.maxDistance)
            {
                return std::unexpected{ Status::InvalidArg };
            }
        }

        if (state_ == State::Degenerate) {
            return std::vector<ParamPoint>{ { 0.0, points_.front() } };
        }

        const auto clampedTolerance = std::max(tolerance, 1e-6);
        const auto numSegments = points_.size() - 3;

        std::vector<ParamPoint> points;
        points.reserve(numSegments * 2 + 1);
        points.emplace_back(0.0, points_[1]);

        for (std::size_t segmentIndex{ 1 }; segmentIndex <= numSegments; ++segmentIndex) {
            const auto& pA = points_[segmentIndex];
            const auto& pB = points_[segmentIndex + 1];

            const auto tA = params_[segmentIndex];
            const auto tB = params_[segmentIndex + 1];

            const double segmentTolerance = cameraLod.has_value()
                ? calculateSegmentTolerance(
                    clampedTolerance,
                    boundingBoxes_[segmentIndex - 1],
                    *cameraLod)
                : clampedTolerance;

            adaptiveSample(segmentIndex, pA, pB, tA, tB, points, segmentTolerance, 0);
        }

        return points;
    }

    // Recursively subdivides a segment interval [tA, tB] by bisection.
    void CatmullRomSpline::adaptiveSample(
        const std::size_t segmentIndex, 
        const Point3D& pA,
        const Point3D& pB, 
        const double tA, 
        const double tB, 
        std::vector<ParamPoint>& points,
        const double tolerance,
        const std::size_t currentDepth) const&
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        assert(
            pA.isFinite() &&
            pB.isFinite() &&
            "Segment endpoints must be finite");

        assert(
            std::isfinite(tA) &&
            std::isfinite(tB) &&
            tA <= tB &&
            "Segment parameter bounds must be finite and ordered");

        assert(
            std::isfinite(tolerance) &&
            tolerance > 0.0 &&
            "tolerance must be finite and strictly positive");

        static constexpr std::size_t maxRecursionDepth{ 16 };

        if (currentDepth >= maxRecursionDepth) {
            points.emplace_back(tB, pB);
            return;
        }

        const auto tM = tA * 0.5 + tB * 0.5;
        if (tM <= tA || tM >= tB) {
            points.emplace_back(tB, pB);
            return;
        }

        const auto middle = interpolate(segmentIndex, tM);
        if (!middle || !middle->isFinite()) {
            points.emplace_back(tB, pB);
            return;
        }

        const auto& pM = *middle;
        const auto chordM = pA.midpoint(pB);
        const auto distance = pM.distanceTo(chordM);

        if (currentDepth == 0 || distance > tolerance) {
            adaptiveSample(segmentIndex, pA, pM, tA, tM, points, tolerance, currentDepth + 1);
            adaptiveSample(segmentIndex, pM, pB, tM, tB, points, tolerance, currentDepth + 1);
        }
        else {
            points.emplace_back(tB, pB);
        }
    }

    // Computes distance-based LOD tolerance.
    double CatmullRomSpline::calculateSegmentTolerance(
        const double baseTolerance, 
        const BoundingBox3D& segmentBox,
        const CameraLodSettings& cameraLod) const&
    {
        assert(
            std::isfinite(baseTolerance) && baseTolerance > 0.0 &&
            "baseTolerance must be finite and strictly positive");

        assert(
            segmentBox.isValid() &&
            "segmentBox must be valid");

        assert(
            cameraLod.isValid() &&
            "cameraLod settings must be valid");

        const auto distance = segmentBox.distanceTo(cameraLod.cameraPos);
        const double clampedDistance = distance
            ? std::clamp(*distance, cameraLod.minDistance, cameraLod.maxDistance)
            : cameraLod.maxDistance;

        const double distanceFactor = clampedDistance / cameraLod.referenceDistance;

        return std::clamp(
            baseTolerance * distanceFactor,
            1e-6,
            std::numeric_limits<double>::max());
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range (either
    // including consecutive duplicates with Duplication::Allow or unique point only
    // with Duplication::Disallow).A value out of that range will be clamped to that
    // range. Returns the control point at the given index.
    std::expected<Point3D, CatmullRomSpline::Status> CatmullRomSpline::pointByPointIndex(
        const std::size_t pointIndex,
        const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = pointsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            const auto offset =
                (boundary_ == Boundary::Opened && extrapolation_ == Extrapolation::Manual)
                ? std::size_t{ 1 }
                : std::size_t{ 0 };

            return rawPoints_[offset + clampedIndex];
        }

        if (state_ == State::Degenerate) {
            return points_.front();
        }

        return points_[clampedIndex + 1];
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the interpolated point on the spline at the
    // given tParam.
    std::expected<Point3D, CatmullRomSpline::Status> CatmullRomSpline::pointByParameter(
        const double tParam) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return points_.front();
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        return interpolate(internalSegmentIndex, clampedT);
    }

    // Evaluates a 3D point on the non-uniform Catmull-Rom spline at globalT using the
    // Barry-Goldman pyramidal recursive linear interpolation algorithm.
    std::expected<Point3D, CatmullRomSpline::Status> CatmullRomSpline::interpolate(
        const std::size_t segmentIndex,
        const double globalT) const&
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        assert(std::isfinite(globalT) && "globalT must be finite");

        const auto& p0 = points_[segmentIndex - 1];
        const auto& p1 = points_[segmentIndex];
        const auto& p2 = points_[segmentIndex + 1];
        const auto& p3 = points_[segmentIndex + 2];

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

        const auto lerp = [globalT](
            const Point3D& a,
            const Point3D& b,
            const double ta,
            const double span) noexcept -> Point3D
        {
            return a + (b - a) * ((globalT - ta) / span);
        };

        const auto a1 = lerp(p0, p1, t0, a1Div);
        const auto a2 = lerp(p1, p2, t1, a2Div);
        const auto a3 = lerp(p2, p3, t2, a3Div);

        const auto b1 = lerp(a1, a2, t0, b1Div);
        const auto b2 = lerp(a2, a3, t1, b2Div);

        const auto c = lerp(b1, b2, t1, a2Div);

        if (!c.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return c;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length).
    // A value out of that range will be clamped to that range. Returns the interpolated
    // point on the spline at the given length.
    std::expected<Point3D, CatmullRomSpline::Status> CatmullRomSpline::pointByLength(
        const double length) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(length)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return points_.front();
        }

        if (length <= 0.0) {
            return points_[1];
        }

        if (length >= totalLength_) {
            return points_[points_.size() - 2];
        }

        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return pointByParameter(*globalT);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range 
    // will be clamped to that range. Returns the interpolated point on the spline 
    // at the given normalized length ratio.
    std::expected<Point3D, CatmullRomSpline::Status> CatmullRomSpline::pointByLengthRatio(
        const double ratio) const& 
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return pointByLength(*length);
    }

    // targetPoint is used to find the closest point on the spline. Returns that closest point
    // along with its parameter on the spline.
    std::expected<ParamPoint, CatmullRomSpline::Status> CatmullRomSpline::closestPoint(
        const Point3D& targetPoint) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        const auto point = pointByParameter(*globalT);
        if (!point) {
            return std::unexpected{ point.error() };
        }

        return ParamPoint{ *globalT, *point };
    }

    // Returns the number of valid spline segments (excluding internal extrapolated
    // control points).
    std::expected<std::size_t, CatmullRomSpline::Status>
        CatmullRomSpline::segmentsCount() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (state_ == State::Degenerate) {
            return 0;
        }

        return points_.size() - 3;
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the index (starting from 0) of the segment
    // containing the given tParam.
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::segmentIndexByParameter(
        const double tParam) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto lastSegmentIndex = points_.size() - 4;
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

    // length is assumed to be in the range >= 0.0 (up to total spline length). A value
    // out of that range will be clamped to that range. Returns the index (starting from 0)
    // of the segment containing the given length.
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::segmentIndexByLength(
        const double length) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(length)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto lastSegmentIndex = points_.size() - 4;
        const auto clampedLength = std::clamp(length, 0.0, totalLength_);

        if (clampedLength <= 0.0) {
            return std::size_t{ 0 };
        }

        if (clampedLength >= totalLength_) {
            return lastSegmentIndex;
        }

        const auto iter = std::ranges::upper_bound(lengths_, clampedLength);

        const auto index = static_cast<std::size_t>(
            std::distance(lengths_.begin(), iter) - 1);

        return std::min(index, lastSegmentIndex);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range 
    // will be clamped to that range. Returns the index (starting from 0) of the
    // segment containing the given normalized length ratio. Returns Status::InvalidSpline 
    // if the spline is Invalid or Degenerate.
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::segmentIndexByLengthRatio(
        const double ratio) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return segmentIndexByLength(*length);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the index (starting from 0) of the segment containing that closest point 
    // (or Status::InvalidSpline if the spline is Invalid or Degenerate).
    std::expected<std::size_t, CatmullRomSpline::Status> CatmullRomSpline::segmentIndexByClosestPoint(
        const Point3D& targetPoint) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return segmentIndexByParameter(*globalT);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range (either
    // including consecutive duplicates with Duplication::Allow or unique points only
    // with Duplication::Disallow). A value out of that range will be clamped to that range.
    // Returns the parameter (in the range 0.0 - 1.0) corresponding to the control point at
    // the given index.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::parameterByPointIndex(
        const std::size_t pointIndex,
        const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = pointsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            return paramsDuplicated_[clampedIndex];
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        return params_[clampedIndex + 1];
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length).
    // A value out of that range will be clamped to that range. Returns the parameter
    // (in the range 0.0 - 1.0) corresponding to the given length along the spline.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::parameterByLength(
        const double length) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(length)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto clampedLength = std::clamp(length, 0.0, totalLength_);

        if (clampedLength <= 0.0) {
            return 0.0;
        }

        if (clampedLength >= totalLength_) {
            return 1.0;
        }

        const auto iter = std::ranges::upper_bound(lengths_, clampedLength);
        assert(iter != lengths_.begin() && iter != lengths_.end());

        const auto lengthsIndex = static_cast<std::size_t>(
            std::distance(lengths_.begin(), iter) - 1);

        const auto segmentIndex = lengthsIndex + 1;
        const auto targetSegmentLength = clampedLength - lengths_[lengthsIndex];

        const auto totalSegmentLength =
            lengths_[lengthsIndex + 1] - lengths_[lengthsIndex];

        if (!std::isfinite(targetSegmentLength) ||
            !std::isfinite(totalSegmentLength) ||
            targetSegmentLength < 0.0 ||
            totalSegmentLength <= 0.0 ||
            targetSegmentLength > totalSegmentLength)
        {
            return std::unexpected{ Status::InvalidLength };
        }

        const auto t1 = params_[segmentIndex];
        const auto t2 = params_[segmentIndex + 1];

        double left{};
        double right{ 1.0 };

        auto localT = std::clamp(targetSegmentLength / totalSegmentLength, left, right);

        static constexpr std::size_t maxIterations{ 32 };
        static constexpr auto absoluteTolerance = 1e-9;
        static constexpr auto relativeTolerance = 1e-9;

        const auto tolerance = absoluteTolerance + relativeTolerance * targetSegmentLength;
        bool converged{};

        for (std::size_t i{}; i < maxIterations; ++i) {
            const auto currentLength = integrateSegmentLength(segmentIndex, localT);
            if (!currentLength || 
                !std::isfinite(*currentLength) || 
                *currentLength < 0.0) 
            {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto error = *currentLength - targetSegmentLength;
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
            const auto velocity = interpolateDerivative(segmentIndex, globalT);
            if (velocity) {
                const auto speed = velocity->magnitude();
                if (std::isfinite(speed) && speed > 0.0) {
                    nextT = localT - error / speed;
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
            const auto finalLength = integrateSegmentLength(segmentIndex, localT);
            if (!finalLength || 
                !std::isfinite(*finalLength) ||
                *finalLength < 0.0) 
            {
                return std::unexpected{ Status::InvalidCalculation };
            }

            if (std::abs(*finalLength - targetSegmentLength) > tolerance) {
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
    // corresponding to the given normalized length ratio along the spline.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::parameterByLengthRatio(
        const double ratio) const& 
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return parameterByLength(*length);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the parameter (in the range 0.0 - 1.0) corresponding to that closest point on the spline.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::parameterByClosestPoint(
        const Point3D& targetPoint) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!targetPoint.isFinite()) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        const std::array<double, 4> sampleLocalTs{ 0.0, 0.25, 0.5, 0.75 };
        static constexpr std::size_t refinementIterations{ 16 };
        
        const auto numSegments = points_.size() - 3;

        double bestLocalT{};
        double bestGlobalT{};
        std::size_t bestSegment{ 1 };
        auto minDistance = std::numeric_limits<double>::max();
        bool hasValidCandidate{};

        for (std::size_t segmentIndex{ 1 }; segmentIndex <= numSegments; ++segmentIndex) {
            if (hasValidCandidate) {
                const auto boxDist = boundingBoxes_[segmentIndex - 1].distanceTo(targetPoint);
                if (boxDist && *boxDist >= minDistance) {
                    continue;
                }
            }
            
            const auto t1 = params_[segmentIndex];
            const auto t2 = params_[segmentIndex + 1];
            const auto span = t2 - t1;


            for (const auto localT : sampleLocalTs) {
                const auto globalT = t1 + localT * span;

                const auto point = interpolate(segmentIndex, globalT);
                if (!point || !point->isFinite()) {
                    continue;
                }

                const auto distance = point->distanceTo(targetPoint);
                if (std::isfinite(distance) &&
                    (!hasValidCandidate || distance < minDistance))
                {
                    hasValidCandidate = true;
                    minDistance = distance;
                    bestSegment = segmentIndex;
                    bestLocalT = localT;
                    bestGlobalT = globalT;
                }
            }
        }

        const auto endGlobalT = params_[numSegments + 1];
        const auto lastPoint = interpolate(numSegments, endGlobalT);

        if (lastPoint && lastPoint->isFinite()) {
            const auto distance = lastPoint->distanceTo(targetPoint);
            if (std::isfinite(distance) &&
                (!hasValidCandidate || distance < minDistance))
            {
                hasValidCandidate = true;
                minDistance = distance;
                bestSegment = numSegments;
                bestLocalT = 1.0;
                bestGlobalT = endGlobalT;
            }
        }

        if (!hasValidCandidate) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto applyRefinement = [&](const std::size_t segmentIndex) {
            const auto refined = goldenRatioRefinement(
                segmentIndex, 
                targetPoint, 
                refinementIterations);

            if (refined) {
                const auto [refinedGlobalT, refinedDistance] = *refined;
                if (refinedDistance < minDistance) {
                    minDistance = refinedDistance;
                    bestGlobalT = refinedGlobalT;
                }
            }
        };

        if (bestSegment != 1 && bestLocalT == 0.0) {
            applyRefinement(bestSegment - 1);
            applyRefinement(bestSegment);
        }
        else {
            applyRefinement(bestSegment);
        }

        if (!std::isfinite(bestGlobalT)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(bestGlobalT, 0.0, 1.0);
    }

    // Refines the closest-point parameter on a segment via Golden-Section Search.
    std::expected<std::pair<double, double>, CatmullRomSpline::Status> CatmullRomSpline::goldenRatioRefinement(
        const std::size_t segmentIndex, 
        const Point3D& targetPoint, 
        const std::size_t iterations) const&
    {
        assert(
            points_.size() >= 4 &&
            params_.size() == points_.size() &&
            "Spline points and params must be initialized");

        assert(
            segmentIndex >= 1 &&
            segmentIndex + 2 < points_.size() &&
            "segmentIndex is out of valid segment range");

        assert(targetPoint.isFinite() && "targetPoint must be finite");
        assert(iterations > 0 && "iterations must be greater than zero");

        static constexpr auto goldenRatioConjugate{ 0.61803398874989484820 };

        auto left = params_[segmentIndex];
        auto right = params_[segmentIndex + 1];

        assert(
            std::isfinite(left) &&
            std::isfinite(right) &&
            left < right &&
            "Segment knot bounds must be finite and strictly increasing");

        const auto evaluate = [&](const double globalT) noexcept -> std::expected<double, Status> {
            const auto point = interpolate(segmentIndex, globalT);
            if (!point || !point->isFinite()) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto distance = point->distanceTo(targetPoint);
            if (!std::isfinite(distance)) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            return distance;
        };

        auto x1 = right - goldenRatioConjugate * (right - left);
        auto x2 = left + goldenRatioConjugate * (right - left);

        auto f1 = evaluate(x1);
        auto f2 = evaluate(x2);

        if (!f1 || !f2) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        for (std::size_t i{}; i < iterations; ++i) {
            if (x1 >= x2) {
                break;
            }

            if (*f1 < *f2) {
                right = x2;
                x2 = x1;
                f2 = f1;

                x1 = right - goldenRatioConjugate * (right - left);
                f1 = evaluate(x1);
            }
            else {
                left = x1;
                x1 = x2;
                f1 = f2;

                x2 = left + goldenRatioConjugate * (right - left);
                f2 = evaluate(x2);
            }

            if (!f1 || !f2) {
                return std::unexpected{ Status::InvalidCalculation };
            }
        }

        const auto refinedGlobalT = 0.5 * left + 0.5 * right;
        const auto refinedDistance = evaluate(refinedGlobalT);
        if (!refinedDistance) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::make_pair(refinedGlobalT, *refinedDistance);
    }

    // Returns the normalized knot parameters (in the range 0.0 - 1.0) for the 
    // active control points (excluding internal phantom guide points and the 
    // wrap-around closing point for closed splines), either including 
    // consecutive duplicates (Duplication::Allow) or unique points only 
    // (Duplication::Disallow).
    std::expected<std::vector<double>, CatmullRomSpline::Status>
        CatmullRomSpline::params(const Duplication duplication) const&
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

    // Returns the cumulative arc lengths from the start of the spline to each 
    // active control point (excluding internal phantom guide points and the
    // wrap-around closing point for closed splines), either including consecutive
    // duplicates (Duplication::Allow) or unique points only (Duplication::Disallow).
    std::expected<std::vector<double>, CatmullRomSpline::Status> CatmullRomSpline::lengths(
        const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            return lengthsDuplicated_;
        }

        switch (boundary_) {
        case Boundary::Opened:
            return lengths_;
        case Boundary::Closed:
            return std::vector<double>{ lengths_.begin(), lengths_.end() - 1 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns the normalized cumulative arc-length ratios (in the range 0.0 - 1.0) 
    // for each active control point (excluding internal phantom guide points and the 
    // wrap-around closing point for closed splines), either including consecutive 
    // duplicates (Duplication::Allow) or unique points only (Duplication::Disallow).
    std::expected<std::vector<double>, CatmullRomSpline::Status>
        CatmullRomSpline::lengthsRatios(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            return lengthsRatiosDuplicated_;
        }

        switch (boundary_) {
        case Boundary::Opened:
            return lengthsRatios_;
        case Boundary::Closed:
            return std::vector<double>{ lengthsRatios_.begin(), lengthsRatios_.end() - 1 };
        default:
            return std::unexpected{ Status::InvalidSpline };
        }
    }

    // Returns combined tuples of normalized parameter, cumulative arc length,
    // and length ratio for each active control point (excluding internal phantom
    // guide points and the wrap-around closing point for closed splines), either
    // including consecutive duplicates (Duplication::Allow) or unique points only
    // (Duplication::Disallow).
    std::expected<std::vector<ParamLengthRatio>, CatmullRomSpline::Status>
        CatmullRomSpline::paramsLengthsRatios(const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (duplication == Duplication::Allow) {
            const auto count = pointsDuplicationFlags_.size();
            std::vector<ParamLengthRatio> result;
            result.reserve(count);

            for (const auto& [param, length, ratio] : std::views::zip(
                paramsDuplicated_,
                lengthsDuplicated_,
                lengthsRatiosDuplicated_))
            {
                result.push_back({ param, length, ratio });
            }

            return result;
        }

        if (state_ == State::Degenerate) {
            return std::vector<ParamLengthRatio>{ { 0.0, 0.0, 0.0 } };
        }

        const auto count = pointsCount();
        if (!count) {
            return std::unexpected{ Status::InvalidSpline };
        }

        std::vector<ParamLengthRatio> result;
        result.reserve(*count);

        for (const auto& [param, length, ratio] : std::views::zip(
            params_ | std::views::drop(1) | std::views::take(*count),
            lengths_,
            lengthsRatios_))
        {
            result.push_back({ param, length, ratio });
        }

        return result;
    }

    // Returns the total arc length of the spline (or 0.0 if the spline is 
    // in State::Degenerate).
    std::expected<double, CatmullRomSpline::Status>
        CatmullRomSpline::totalLength() const& noexcept
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        return totalLength_;
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range (either
    // including consecutive duplicates with Duplication::Allow or unique rotations only
    // with Duplication::Disallow). A value out of that range will be clamped to that range.
    // Returns the cumulative length along the spline from the start to the control point
    // at the given index.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::lengthByPointIndex(
        const std::size_t pointIndex,
        const Duplication duplication) const&
    {
        if (duplication != Duplication::Allow && duplication != Duplication::Disallow) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto count = pointsCount(duplication);
        if (!count) {
            return std::unexpected{ count.error() };
        }

        const auto clampedIndex = std::clamp(pointIndex, std::size_t{ 0 }, *count - 1);

        if (duplication == Duplication::Allow) {
            return lengthsDuplicated_[clampedIndex];
        }

        return lengths_[clampedIndex];
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the cumulative length along the spline from
    // the start to the given tParam.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::lengthByParameter(
        const double tParam) const&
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
            return totalLength_;
        }

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        const auto lengthsIndex = *segmentIndex;
        assert(
            lengthsIndex < lengths_.size() &&
            "lengthsIndex is out of lengths_ bounds");

        const auto t1 = params_[internalSegmentIndex];
        const auto t2 = params_[internalSegmentIndex + 1];
        
        const auto span = t2 - t1;
        assert(
            std::isfinite(span) &&
            span > 0.0 &&
            "Segment knot span must be finite and strictly positive");

        const auto localT = std::clamp((clampedT - t1) / span, 0.0, 1.0);
        const auto partialLength = integrateSegmentLength(internalSegmentIndex, localT);
        
        if (!partialLength ||
            !std::isfinite(*partialLength) ||
            *partialLength < 0.0)
        {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto totalAccumulatedLength = lengths_[lengthsIndex] + *partialLength;
        if (!std::isfinite(totalAccumulatedLength)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(totalAccumulatedLength, 0.0, totalLength_);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will
    // be clamped to that range. Returns the length along the spline corresponding
    // to the given ratio.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::lengthByLengthRatio(
        const double ratio) const& 
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(ratio)) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto clampedRatio = std::clamp(ratio, 0.0, 1.0);
        const auto length = clampedRatio * totalLength_;

        if (!std::isfinite(length)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return length;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length).
    // A value out of that range will be clamped to that range. Returns the
    // normalized length ratio (in the range 0.0 - 1.0) corresponding to the given
    // length along the spline.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::lengthRatioByLength(
        const double length) const& 
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(length)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return 0.0;
        }

        if (totalLength_ <= 0.0) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto clampedLength = std::clamp(length, 0.0, totalLength_);
        const auto ratio = clampedLength / totalLength_;

        if (!std::isfinite(ratio)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return std::clamp(ratio, 0.0, 1.0);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the cumulative length along the spline from the start to that closest point.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::lengthByClosestPoint(
        const Point3D& targetPoint) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return lengthByParameter(*globalT);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range. A value out of
    // that range will be clamped to that range. Returns the tangent vector at the control point
    // at the given index, normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::tangentByPointIndex(
        const std::size_t pointIndex, 
        const bool normalized,
        const Duplication duplication) const&
    {
        const auto globalT = parameterByPointIndex(pointIndex, duplication);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return tangentByParameter(*globalT, normalized);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the tangent vector at the given tParam, normalized to unit length if
    // normalized is true. In State::Degenerate, returns a zero vector if normalized is false,
    // or Status::InvalidSpline if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::tangentByParameter(
        const double tParam, 
        const bool normalized) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            if (normalized) {
                return std::unexpected{ Status::InvalidSpline };
            }
            return Vector3D{ 0.0, 0.0, 0.0 };
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        const auto velocity = interpolateDerivative(internalSegmentIndex, clampedT);
        if (!velocity) {
            return std::unexpected{ velocity.error() };
        }

        if (!velocity->isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (normalized) {
            const auto result = velocity->normalized();
            if (!result) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            return *result;
        }

        return *velocity;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). A value out of that
    // range will be clamped to that range. Returns the tangent vector at the given length along
    // the spline, normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::tangentByLength(
        const double length, 
        const bool normalized) const&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return tangentByParameter(*globalT, normalized);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the tangent vector at the given length ratio along the spline,
    // normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::tangentByLengthRatio(
        const double ratio, 
        const bool normalized) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return tangentByLength(*length, normalized);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the tangent vector at that closest point on the spline, normalized to unit length
    // if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::tangentByClosestPoint(
        const Point3D& targetPoint, 
        const bool normalized) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return tangentByParameter(*globalT, normalized);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range. A value out of
    // that range will be clamped to that range. Returns the normal vector at the control point
    // at the given index, normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::normalByPointIndex(
        const std::size_t pointIndex, 
        const bool normalized,
        const Duplication duplication) const&
    {
        const auto globalT = parameterByPointIndex(pointIndex, duplication);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return normalByParameter(*globalT, normalized);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the normal vector at the given tParam, normalized to unit length if
    // normalized is true. In State::Degenerate, returns a zero vector if normalized is false, 
    // or Status::InvalidSpline if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::normalByParameter(
        const double tParam, 
        const bool normalized) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            if (normalized) {
                return std::unexpected{ Status::InvalidSpline };
            }
            return Vector3D{ 0.0, 0.0, 0.0 };
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        const auto velocity = interpolateDerivative(internalSegmentIndex, clampedT);
        if (!velocity) {
            return std::unexpected{ velocity.error() };
        }

        const auto tangent = velocity->normalized();
        if (!tangent) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto acceleration = interpolateSecondDerivative(internalSegmentIndex, clampedT);
        if (!acceleration) {
            return std::unexpected{ acceleration.error() };
        }

        if (!acceleration->isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto dot = acceleration->dot(*tangent);
        const auto perpendicularPart = *acceleration - (*tangent * dot);

        if (!perpendicularPart.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (normalized) {
            const auto result = perpendicularPart.normalized();
            if (!result) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            return *result;
        }

        return perpendicularPart;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). A value out of that
    // range will be clamped to that range. Returns the normal vector at the given length along
    // the spline, normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::normalByLength(
        const double length, 
        const bool normalized) const&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return normalByParameter(*globalT, normalized);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the normal vector at the given length ratio along the spline,
    // normalized to unit length if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::normalByLengthRatio(
        const double ratio, 
        const bool normalized) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return normalByLength(*length, normalized);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the normal vector at that closest point on the spline, normalized to unit length
    // if normalized is true.
    std::expected<Vector3D, CatmullRomSpline::Status> CatmullRomSpline::normalByClosestPoint(
        const Point3D& targetPoint, 
        const bool normalized) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return normalByParameter(*globalT, normalized);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range. A value out of
    // that range will be clamped to that range. Returns the curvature of the spline at the control
    // point at the given index.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::curvatureByPointIndex(
        const std::size_t pointIndex,
        const Duplication duplication) const&
    {
        const auto globalT = parameterByPointIndex(pointIndex, duplication);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return curvatureByParameter(*globalT);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range
    // will be clamped to that range. Returns the curvature of the spline at the 
    // given tParam. Returns Status::InvalidSpline if the spline is Invalid or Degenerate.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::curvatureByParameter(
        const double tParam) const&
    {
        if (state_ == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (!std::isfinite(tParam)) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto clampedT = std::clamp(tParam, 0.0, 1.0);

        const auto segmentIndex = segmentIndexByParameter(clampedT);
        if (!segmentIndex) {
            return std::unexpected{ segmentIndex.error() };
        }

        const auto internalSegmentIndex = *segmentIndex + 1;

        const auto velocity = interpolateDerivative(internalSegmentIndex, clampedT);
        if (!velocity) {
            return std::unexpected{ velocity.error() };
        }

        if (!velocity->isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto acceleration = interpolateSecondDerivative(internalSegmentIndex, clampedT);
        if (!acceleration) {
            return std::unexpected{ acceleration.error() };
        }

        if (!acceleration->isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double dt2 = params_[internalSegmentIndex + 1] - params_[internalSegmentIndex];
        const auto globalVelocity = *velocity / dt2;
        if (!globalVelocity) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double speed = globalVelocity->magnitude();
        if (!std::isfinite(speed) || speed == 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const auto cross = globalVelocity->cross(*acceleration);
        if (!cross.isFinite()) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double crossMagnitude = cross.magnitude();
        if (!std::isfinite(crossMagnitude)) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        const double curvature = ((crossMagnitude / speed) / speed) / speed;

        if (!std::isfinite(curvature) || curvature < 0.0) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return curvature;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). A value out of that
    // range will be clamped to that range. Returns the curvature of the spline at the given length.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::curvatureByLength(
        const double length) const&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return curvatureByParameter(*globalT);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns the curvature of the spline at the given length ratio.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::curvatureByLengthRatio(
        const double ratio) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return curvatureByLength(*length);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns the curvature of the spline at that closest point.
    std::expected<double, CatmullRomSpline::Status> CatmullRomSpline::curvatureByClosestPoint(
        const Point3D& targetPoint) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return curvatureByParameter(*globalT);
    }

    // pointIndex starts from 0 and is assumed to be in the valid point range. A value out of
    // that range will be clamped to that range. Returns an orthonormal tangent basis (using +Y as
    // reference up, or +Z when nearly collinear) oriented according to the given coordinate system
    // (LeftHanded or RightHanded) at the control point at the given index.
    std::expected<TangentBasis, CatmullRomSpline::Status> CatmullRomSpline::basisByPointIndex(
        const std::size_t pointIndex,
        const CoordinateSystem system,
        const Duplication duplication) const&
    {
        const auto globalT = parameterByPointIndex(pointIndex, duplication);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return basisByParameter(*globalT, system);
    }

    // tParam is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns an orthonormal tangent basis (using +Y as reference up, or +Z when nearly
    // collinear) oriented according to the given coordinate system (LeftHanded or RightHanded).
    std::expected<TangentBasis, CatmullRomSpline::Status> CatmullRomSpline::basisByParameter(
        const double tParam, 
        const CoordinateSystem system) const&
    {
        const auto tangent = tangentByParameter(tParam, true);
        if (!tangent) {
            return std::unexpected{ tangent.error() };
        }

        TangentBasis basis;
        basis.tangent = *tangent;

        Vector3D up{ 0.0, 1.0, 0.0 };
        if (std::abs(basis.tangent.dot(up)) > 0.999) {
            up = { 0.0, 0.0, 1.0 };
        }

        switch (system) {
        case CoordinateSystem::LeftHanded:
            basis.binormal = up.cross(basis.tangent);
            break;
        case CoordinateSystem::RightHanded:
            basis.binormal = basis.tangent.cross(up);
            break;
        default:
            return std::unexpected{ Status::InvalidArg };
        }

        if (basis.binormal.normalize() != Vector3D::Status::Success) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        switch (system) {
        case CoordinateSystem::LeftHanded:
            basis.normal = basis.tangent.cross(basis.binormal);
            break;
        case CoordinateSystem::RightHanded:
            basis.normal = basis.binormal.cross(basis.tangent);
            break;
        default:
            return std::unexpected{ Status::InvalidArg };
        }

        if (basis.normal.normalize() != Vector3D::Status::Success) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        if (!basis.tangent.isFinite() ||
            !basis.binormal.isFinite() ||
            !basis.normal.isFinite())
        {
            return std::unexpected{ Status::InvalidCalculation };
        }

        return basis;
    }

    // length is assumed to be in the range >= 0.0 (up to total spline length). A value out of that
    // range will be clamped to that range. Returns an orthonormal tangent basis (using +Y as
    // reference up, or +Z when nearly collinear) oriented according to the given coordinate system
    // (LeftHanded or RightHanded) at the given length along the spline.
    std::expected<TangentBasis, CatmullRomSpline::Status> CatmullRomSpline::basisByLength(
        const double length, 
        const CoordinateSystem system) const&
    {
        const auto globalT = parameterByLength(length);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return basisByParameter(*globalT, system);
    }

    // ratio is assumed to be in the range 0.0 - 1.0. A value out of that range will be clamped to
    // that range. Returns an orthonormal tangent basis (using +Y as reference up, or +Z when nearly
    // collinear) oriented according to the given coordinate system (LeftHanded or RightHanded)
    // at the given length ratio along the spline.
    std::expected<TangentBasis, CatmullRomSpline::Status> CatmullRomSpline::basisByLengthRatio(
        const double ratio, 
        const CoordinateSystem system) const&
    {
        const auto length = lengthByLengthRatio(ratio);
        if (!length) {
            return std::unexpected{ length.error() };
        }

        return basisByLength(*length, system);
    }

    // targetPoint must be a finite 3D point and is used to find the closest point on the spline.
    // Returns an orthonormal tangent basis (using +Y as reference up, or +Z when nearly collinear)
    // oriented according to the given coordinate system (LeftHanded or RightHanded) at that closest point.
    std::expected<TangentBasis, CatmullRomSpline::Status> CatmullRomSpline::basisByClosestPoint(
        const Point3D& targetPoint, 
        const CoordinateSystem system) const&
    {
        const auto globalT = parameterByClosestPoint(targetPoint);
        if (!globalT) {
            return std::unexpected{ globalT.error() };
        }

        return basisByParameter(*globalT, system);
    }

    // tolerance must be > 0.0 (clamped to >= 1e-6) and defines the maximum sampling error.
    // cameraLod optionally scales tolerance per segment by distance if its fields are valid.
    // Returns orthonormal frames along adaptive samples via parallel transport (with twist
    // distribution for Closed splines) in the given coordinate system (LeftHanded or RightHanded).
    std::expected<std::vector<TangentBasisEx>, CatmullRomSpline::Status> 
        CatmullRomSpline::adaptiveBasisesByParallelTransport(
        const double tolerance, 
        const std::optional<CameraLodSettings>& cameraLod,
        const CoordinateSystem system) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (system != CoordinateSystem::LeftHanded && system != CoordinateSystem::RightHanded) {
            return std::unexpected{ Status::InvalidArg };
        }

        const auto samples = adaptiveSample(tolerance, cameraLod);
        if (!samples) {
            return std::unexpected{ samples.error() };
        }

        const auto& sampleList = samples.value();
        if (sampleList.empty()) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto computeBinormal = [system](const Vector3D& tangent, const Vector3D& normal)
            -> std::expected<Vector3D, Status>
            {
                Vector3D result;
                switch (system) {
                case CoordinateSystem::LeftHanded:
                    result = normal.cross(tangent);
                    break;
                case CoordinateSystem::RightHanded:
                    result = tangent.cross(normal);
                    break;
                default:
                    return std::unexpected{ Status::InvalidArg };
                }

                if (result.normalize() != Vector3D::Status::Success) {
                    return std::unexpected{ Status::InvalidCalculation };
                }

                return result;
            };

        const auto numSamples = sampleList.size();

        std::vector<TangentBasisEx> basises;
        basises.reserve(numSamples);

        std::vector<double> arcLengths;
        if (boundary_ == Boundary::Closed) {
            arcLengths.reserve(numSamples);
            arcLengths.push_back(0.0);
        }

        const auto firstTangent = tangentByParameter(sampleList.front().tParam, true);
        if (!firstTangent) {
            return std::unexpected{ firstTangent.error() };
        }

        auto prevTangent = firstTangent->normalized();
        if (!prevTangent) {
            return std::unexpected{ Status::InvalidCalculation };
        }

        Vector3D up{ 0.0, 1.0, 0.0 };
        if (std::abs(prevTangent->dot(up)) > 0.999) {
            up = { 0.0, 0.0, 1.0 };
        }

        const auto initialNormal = (up - *prevTangent * up.dot(*prevTangent)).normalized();
        if (!initialNormal) {
            return std::unexpected{ Status::InvalidCalculation };
        }
        auto normal = *initialNormal;

        const auto initialBinormal = computeBinormal(*prevTangent, normal);
        if (!initialBinormal) {
            return std::unexpected{ initialBinormal.error() };
        }
        auto binormal = *initialBinormal;

        basises.push_back({
            *prevTangent,
            binormal,
            normal,
            sampleList.front().point
            });

        for (std::size_t i{ 1 }; i < numSamples; ++i) {
            const auto tangent = tangentByParameter(sampleList[i].tParam);
            if (!tangent) {
                return std::unexpected{ tangent.error() };
            }

            const auto currTangent = tangent->normalized();
            if (!currTangent) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            if (boundary_ == Boundary::Closed) {
                const auto segmentLength = sampleList[i].point.distanceTo(sampleList[i - 1].point);
                arcLengths.push_back(arcLengths.back() + segmentLength);
            }

            const auto rotAxis = prevTangent->cross(*currTangent);
            const auto sinAngle = rotAxis.magnitude();
            const auto cosAngle = std::clamp(prevTangent->dot(*currTangent), -1.0, 1.0);

            if (sinAngle > 1e-6) {
                const auto axis = rotAxis / sinAngle;
                if (!axis) {
                    return std::unexpected{ Status::InvalidCalculation };
                }

                normal = normal * cosAngle
                    + axis->cross(normal) * sinAngle
                    + *axis * (axis->dot(normal) * (1.0 - cosAngle));
            }
            else if (cosAngle < 0.0) {
                normal = -normal;
            }

            const auto newNormal = (normal - *currTangent * normal.dot(*currTangent)).normalized();
            if (!newNormal) {
                return std::unexpected{ Status::InvalidCalculation };
            }
            normal = *newNormal;

            const auto newBinormal = computeBinormal(*currTangent, normal);
            if (!newBinormal) {
                return std::unexpected{ newBinormal.error() };
            }
            binormal = *newBinormal;

            basises.push_back({
                *currTangent,
                binormal,
                normal,
                sampleList[i].point
                });

            prevTangent = currTangent;
        }

        if (boundary_ == Boundary::Closed &&
            basises.size() > 2 &&
            arcLengths.back() > 1e-9)
        {
            const auto& first = basises.front();
            const auto& last = basises.back();

            const auto targetNormal =
                (first.normal - last.tangent * first.normal.dot(last.tangent)).normalized();

            if (!targetNormal) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            const auto cosError = std::clamp(last.normal.dot(*targetNormal), -1.0, 1.0);
            const auto sinError = last.binormal.dot(*targetNormal);
            const auto totalTwistError = std::atan2(sinError, cosError);

            const auto totalLength = arcLengths.back();
            const auto basisCount = basises.size();

            for (std::size_t i{ 1 }; i < basisCount; ++i) {
                const auto factor = arcLengths[i] / totalLength;
                const auto correctionAngle = totalTwistError * factor;

                const auto cosA = std::cos(correctionAngle);
                const auto sinA = std::sin(correctionAngle);

                auto& basis = basises[i];

                const auto newNormal = (basis.normal * cosA + basis.binormal * sinA).normalized();
                if (!newNormal) {
                    return std::unexpected{ Status::InvalidCalculation };
                }

                const auto newBinormal = computeBinormal(basis.tangent, *newNormal);
                if (!newBinormal) {
                    return std::unexpected{ newBinormal.error() };
                }

                basis.normal = *newNormal;
                basis.binormal = *newBinormal;
            }
        }

        return basises;
    }

    // tolerance must be > 0.0 (clamped to >= 1e-6) and defines the maximum sampling error.
    // cameraLod optionally scales tolerance per segment by distance if its fields are valid.
    // orientation selects how worldUpSpline is sampled (by tParam or ClosestPoint); if worldUpSpline
    // is nullopt, +Y is used as up (falling back to +Z or +X when nearly collinear with tangent).
    // Returns orthonormal frames along adaptive samples in the given coordinate system.
    // Returns Status::InvalidSpline if the spline is Invalid or Degenerate (or if worldUpSpline is Invalid)
    std::expected<std::vector<TangentBasisEx>, CatmullRomSpline::Status>
        CatmullRomSpline::adaptiveBasisesByWorldUp(
        const double tolerance,
        const std::optional<CameraLodSettings>& cameraLod,
        const BasisesWorldUpOrientation orientation,
        const std::optional<std::reference_wrapper<const CatmullRomSpline>>& worldUpSpline,
        const CoordinateSystem system) const&
    {
        if (state_ == State::Invalid || state_ == State::Degenerate) {
            return std::unexpected{ Status::InvalidSpline };
        }

        if (system != CoordinateSystem::LeftHanded && system != CoordinateSystem::RightHanded) {
            return std::unexpected{ Status::InvalidArg };
        }

        if (orientation != BasisesWorldUpOrientation::tParam &&
            orientation != BasisesWorldUpOrientation::ClosestPoint)
        {
            return std::unexpected{ Status::InvalidArg };
        }

        if (worldUpSpline && worldUpSpline->get().state() == State::Invalid) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto samples = adaptiveSample(tolerance, cameraLod);
        if (!samples) {
            return std::unexpected{ samples.error() };
        }

        const auto& sampleList = samples.value();
        if (sampleList.empty()) {
            return std::unexpected{ Status::InvalidSpline };
        }

        const auto numSamples = sampleList.size();

        std::vector<TangentBasisEx> basises;
        basises.reserve(numSamples);

        for (std::size_t i{ 0 }; i < numSamples; ++i) {
            const auto tangent = tangentByParameter(sampleList[i].tParam, true);
            if (!tangent) {
                return std::unexpected{ tangent.error() };
            }

            const auto currTangent = tangent->normalized();
            if (!currTangent) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            Vector3D up{ 0.0, 1.0, 0.0 };

            if (worldUpSpline) {
                const auto& guide = worldUpSpline->get();

                switch (orientation) {
                case BasisesWorldUpOrientation::tParam: {
                    const auto upPoint = guide.pointByParameter(sampleList[i].tParam);
                    if (!upPoint) {
                        return std::unexpected{ upPoint.error() };
                    }

                    const auto direction = (*upPoint - sampleList[i].point).normalized();
                    if (!direction) {
                        return std::unexpected{ Status::InvalidCalculation };
                    }

                    up = *direction;
                }
                break;
                case BasisesWorldUpOrientation::ClosestPoint: {
                    const auto upPoint = guide.closestPoint(sampleList[i].point);
                    if (!upPoint) {
                        return std::unexpected{ upPoint.error() };
                    }

                    const auto direction = (upPoint->point - sampleList[i].point).normalized();
                    if (!direction) {
                        return std::unexpected{ Status::InvalidCalculation };
                    }

                    up = *direction;
                }
                break;
                default:
                    return std::unexpected{ Status::InvalidArg };
                }
            }

            if (std::abs(currTangent->dot(up)) > 0.999) {
                up = { 0.0, 0.0, 1.0 };
                if (std::abs(currTangent->dot(up)) > 0.999) {
                    up = { 1.0, 0.0, 0.0 };
                }
            }

            Vector3D binormal;
            switch (system) {
            case CoordinateSystem::LeftHanded:
                binormal = up.cross(*currTangent);
                break;
            case CoordinateSystem::RightHanded:
                binormal = currTangent->cross(up);
                break;
            default:
                return std::unexpected{ Status::InvalidArg };
            }

            if (binormal.normalize() != Vector3D::Status::Success) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            Vector3D normal;
            switch (system) {
            case CoordinateSystem::LeftHanded:
                normal = currTangent->cross(binormal);
                break;
            case CoordinateSystem::RightHanded:
                normal = binormal.cross(*currTangent);
                break;
            default:
                return std::unexpected{ Status::InvalidArg };
            }

            if (normal.normalize() != Vector3D::Status::Success) {
                return std::unexpected{ Status::InvalidCalculation };
            }

            basises.push_back({
                *currTangent,
                binormal,
                normal,
                sampleList[i].point
            });
        }

        return basises;
    }
}