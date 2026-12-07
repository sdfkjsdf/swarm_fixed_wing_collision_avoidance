#include <collision_avoidance/coordinate/CommonNedTransform.hpp>

#include <algorithm>
#include <cmath>

namespace collision_avoidance::coordinate
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kWgs84SemiMajorAxisM = 6378137.0;
constexpr double kWgs84EccentricitySquared = 6.69437999014e-3;

bool validReference(const GeodeticReference & reference)
{
    return std::isfinite(reference.latitude_deg)
        && std::isfinite(reference.longitude_deg)
        && std::isfinite(reference.altitude_m)
        && std::abs(reference.latitude_deg) <= 90.0
        && std::abs(reference.longitude_deg) <= 180.0;
}

}  // namespace

CommonNedTransform::CommonNedTransform(const GeodeticReference & common_reference)
: m_common_reference(common_reference)
{
    if (!validReference(common_reference)) {
        return;
    }

    const double latitude_rad = common_reference.latitude_deg * kDegreesToRadians;
    const double sin_latitude = std::sin(latitude_rad);
    const double denominator = std::sqrt(
        1.0 - kWgs84EccentricitySquared * sin_latitude * sin_latitude);
    m_transverse_radius_m = kWgs84SemiMajorAxisM / denominator;
    m_meridional_radius_m = kWgs84SemiMajorAxisM
        * (1.0 - kWgs84EccentricitySquared)
        / (denominator * denominator * denominator);
    m_cos_latitude = std::cos(latitude_rad);
    m_valid = std::isfinite(m_meridional_radius_m)
        && std::isfinite(m_transverse_radius_m)
        && std::isfinite(m_cos_latitude);
}

bool CommonNedTransform::valid() const
{
    return m_valid;
}

bool CommonNedTransform::translationFrom(
    const GeodeticReference & local_reference,
    std::array<double, 3> & translation_ned) const
{
    if (!m_valid || !validReference(local_reference)) {
        return false;
    }

    const double latitude_delta_rad =
        (local_reference.latitude_deg - m_common_reference.latitude_deg)
        * kDegreesToRadians;
    const double longitude_delta_rad =
        (local_reference.longitude_deg - m_common_reference.longitude_deg)
        * kDegreesToRadians;
    translation_ned = {
        latitude_delta_rad * m_meridional_radius_m,
        longitude_delta_rad * m_transverse_radius_m * m_cos_latitude,
        m_common_reference.altitude_m - local_reference.altitude_m,
    };
    return std::isfinite(translation_ned[0])
        && std::isfinite(translation_ned[1])
        && std::isfinite(translation_ned[2]);
}

// PX4 EKF local positions use a spherical azimuthal equidistant map.
bool CommonNedTransform::px4MapTranslationAt(
    const GeodeticReference & local_reference, double north_m, double east_m,
    std::array<double, 3> & translation_ned) const
{
    constexpr double earth_radius_m = 6371000.0;  // PX4 CONSTANTS_RADIUS_OF_EARTH
    const double distance_m = std::hypot(north_m, east_m);
    if (!m_valid || !validReference(local_reference) || !std::isfinite(distance_m)
        || distance_m >= kPi * earth_radius_m) {
        return false;
    }

    // Invert the aircraft's own map at this sample, not just at its origin.
    const double local_lat = local_reference.latitude_deg * kDegreesToRadians;
    const double local_lon = local_reference.longitude_deg * kDegreesToRadians;
    const double arc = distance_m / earth_radius_m;
    const double sinc = distance_m > 0.0 ? std::sin(arc) / distance_m : 1.0 / earth_radius_m;
    const double sin_lat = std::clamp(std::cos(arc) * std::sin(local_lat)
        + north_m * sinc * std::cos(local_lat), -1.0, 1.0);
    const double cos_lat = std::sqrt(std::max(0.0, 1.0 - sin_lat * sin_lat));
    const double lon = local_lon + std::atan2(east_m * sinc,
        std::cos(local_lat) * std::cos(arc) - north_m * sinc * std::sin(local_lat));

    // Project that geographical point onto the common PX4 map.
    const double delta_lon = lon - m_common_reference.longitude_deg * kDegreesToRadians;
    const double sin_origin = std::sin(m_common_reference.latitude_deg * kDegreesToRadians);
    const double north = m_cos_latitude * sin_lat - sin_origin * cos_lat * std::cos(delta_lon);
    const double east = cos_lat * std::sin(delta_lon);
    const double radial = sin_origin * sin_lat + m_cos_latitude * cos_lat * std::cos(delta_lon);
    const double transverse = std::hypot(north, east);
    if (transverse < 1.e-12 && radial < 0.0) {
        return false;  // The common map has no unique direction at its antipode.
    }
    const double scale = transverse > 1.e-12
        ? earth_radius_m * std::atan2(transverse, radial) / transverse : earth_radius_m;
    translation_ned = {scale * north - north_m, scale * east - east_m,
                       m_common_reference.altitude_m - local_reference.altitude_m};
    return true;
}

}  // namespace collision_avoidance::coordinate
