#include "angle_kalman_filter.hpp"
#include "tracker1d.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct FrameSample
{
    int frame = 0;
    bool found = false;
    std::array<double, 3> rawDeg{};
    double errPnpPx = 0.0;
    bool ambiguous = false;
};

struct MetricAccumulator
{
    double deltaMeanAbs[3]{};
    double deltaSquared[3]{};
    double deviationMeanAbs[3]{};
    double deviationSquared[3]{};
    double deviationMaxAbs[3]{};
    int deltaPairs = 0;
    int samples = 0;
};

struct FilterRecord
{
    bool accepted = false;
    bool rejected = false;
    double nis = 0.0;
    std::array<double, 3> angleDeg{};
    std::array<double, 3> rateDegPerSecond{};
};

std::vector<std::string> splitCsv(const std::string& line)
{
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ','))
        fields.push_back(field);
    if (!line.empty() && line.back() == ',')
        fields.emplace_back();
    return fields;
}

double wrapDegrees(double degrees)
{
    return std::atan2(std::sin(degrees * kPi / 180.0),
                      std::cos(degrees * kPi / 180.0)) *
           180.0 / kPi;
}

double angularDifference(double a, double b)
{
    return wrapDegrees(a - b);
}

class LegacyAngleFilter
{
public:
    LegacyAngleFilter()
    {
        filters_[0].q = 2.0;
        filters_[0].r = 0.25;
        filters_[1].q = 1.0;
        filters_[1].r = 0.25;
        filters_[2].q = 0.5;
        filters_[2].r = 0.50;
    }

    void reset()
    {
        for (auto& filter : filters_)
            filter.reset();
    }

    void predict(double dt)
    {
        for (auto& filter : filters_)
            filter.predict(dt);
    }

    std::array<double, 3> update(const std::array<double, 3>& measurement, double dt)
    {
        std::array<double, 3> result{};
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            double value = measurement[axis];
            if (filters_[axis].inited && axis != 1)
                value = filters_[axis].p + angularDifference(value, filters_[axis].p);
            result[axis] = filters_[axis].update(value, dt);
            if (axis != 1)
                result[axis] = wrapDegrees(result[axis]);
        }
        return result;
    }

private:
    std::array<Tracker1D, 3> filters_;
};

void addMetrics(MetricAccumulator& metrics,
                const std::array<double, 3>& raw,
                const std::array<double, 3>& filtered)
{
    static constexpr double kWrappingAxis[] = {true, false, true};
    for (int axis = 0; axis < 3; ++axis)
    {
        const double deviation =
            kWrappingAxis[axis] ? std::abs(angularDifference(filtered[axis], raw[axis]))
                                : std::abs(filtered[axis] - raw[axis]);
        metrics.deviationMeanAbs[axis] += deviation;
        metrics.deviationSquared[axis] += deviation * deviation;
        metrics.deviationMaxAbs[axis] =
            std::max(metrics.deviationMaxAbs[axis], deviation);
    }
    ++metrics.samples;
}

void addDelta(MetricAccumulator& metrics,
              const std::array<double, 3>& previous,
              const std::array<double, 3>& current)
{
    static constexpr bool kWrappingAxis[] = {true, false, true};
    for (int axis = 0; axis < 3; ++axis)
    {
        const double delta = kWrappingAxis[axis]
                                 ? angularDifference(current[axis], previous[axis])
                                 : current[axis] - previous[axis];
        metrics.deltaMeanAbs[axis] += std::abs(delta);
        metrics.deltaSquared[axis] += delta * delta;
    }
    ++metrics.deltaPairs;
}

void printMetrics(const char* name, const MetricAccumulator& metrics)
{
    std::cout << "  " << name << ":\n";
    for (int axis = 0; axis < 3; ++axis)
    {
        const double jitterMean =
            metrics.deltaPairs > 0 ? metrics.deltaMeanAbs[axis] / metrics.deltaPairs : 0.0;
        const double jitterRms =
            metrics.deltaPairs > 0
                ? std::sqrt(metrics.deltaSquared[axis] / metrics.deltaPairs)
                : 0.0;
        const double deviationMean =
            metrics.samples > 0 ? metrics.deviationMeanAbs[axis] / metrics.samples : 0.0;
        std::cout << "    axis " << axis << ": delta_mean_abs=" << jitterMean
                  << " deg, delta_rms=" << jitterRms
                  << " deg, deviation_from_raw=" << deviationMean
                  << " deg, max_deviation=" << metrics.deviationMaxAbs[axis] << " deg\n";
    }
}

double parseDouble(const std::map<std::string, int>& columns,
                   const std::vector<std::string>& row,
                   const std::string& name)
{
    const int index = columns.at(name);
    if (index < 0 || index >= static_cast<int>(row.size()) || row[index].empty())
        return 0.0;
    return std::stod(row[index]);
}

void printUsage(const char* program)
{
    std::cerr << "Usage: " << program << " <yaw_opt_log.csv> [options]\n"
              << "  --fps <value>              nominal frame rate (default 30)\n"
              << "  --adaptive                 scale R from err_pnp and ambiguous\n"
              << "  --no-nis                   disable NIS gate\n"
              << "  --nis-threshold <value>    chi-square gate (default 7.814727903)\n"
              << "  --inflate-nis              inflate R instead of rejecting a NIS outlier\n"
              << "  --accel-scale <value>      multiply acceleration process variance\n"
              << "  --measurement-scale <value> multiply measurement variance\n"
              << "  --output <trace.csv>       write raw/legacy/six-state per-frame trace\n";
}
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        printUsage(argv[0]);
        return 2;
    }

    const std::string inputPath = argv[1];
    double fps = 30.0;
    bool adaptive = false;
    bool nisGate = true;
    bool inflateOnNis = false;
    double nisThreshold = 7.814727903;
    double accelerationScale = 1.0;
    double measurementScale = 1.0;
    std::string outputPath;

    for (int i = 2; i < argc; ++i)
    {
        const std::string argument = argv[i];
        if (argument == "--fps" && i + 1 < argc)
            fps = std::stod(argv[++i]);
        else if (argument == "--adaptive")
            adaptive = true;
        else if (argument == "--no-nis")
            nisGate = false;
        else if (argument == "--inflate-nis")
            inflateOnNis = true;
        else if (argument == "--nis-threshold" && i + 1 < argc)
            nisThreshold = std::stod(argv[++i]);
        else if (argument == "--accel-scale" && i + 1 < argc)
            accelerationScale = std::stod(argv[++i]);
        else if (argument == "--measurement-scale" && i + 1 < argc)
            measurementScale = std::stod(argv[++i]);
        else if (argument == "--output" && i + 1 < argc)
            outputPath = argv[++i];
        else
        {
            printUsage(argv[0]);
            return 2;
        }
    }
    if (!(fps > 0.0) || !(nisThreshold > 0.0) ||
        !(accelerationScale > 0.0) || !(measurementScale > 0.0))
    {
        std::cerr << "fps and NIS threshold must be positive\n";
        return 2;
    }

    std::ifstream input(inputPath);
    if (!input.is_open())
    {
        std::cerr << "Cannot open input: " << inputPath << '\n';
        return 1;
    }
    std::string header;
    if (!std::getline(input, header))
    {
        std::cerr << "Empty input\n";
        return 1;
    }
    const auto headerFields = splitCsv(header);
    std::map<std::string, int> columns;
    for (int i = 0; i < static_cast<int>(headerFields.size()); ++i)
        columns[headerFields[static_cast<std::size_t>(i)]] = i;
    for (const char* required : {"frame", "found", "control_yaw_raw",
                                 "control_pitch_raw", "control_roll_raw",
                                 "err_pnp_px", "ambiguous"})
    {
        if (!columns.count(required))
        {
            std::cerr << "Missing CSV column: " << required << '\n';
            return 1;
        }
    }

    std::vector<FrameSample> samples;
    std::string line;
    int totalRows = 0;
    while (std::getline(input, line))
    {
        ++totalRows;
        if (line.empty() || line.find(',') == std::string::npos)
            continue;
        const auto fields = splitCsv(line);
        if (static_cast<int>(fields.size()) < static_cast<int>(headerFields.size()))
            continue;
        FrameSample sample;
        sample.frame = static_cast<int>(parseDouble(columns, fields, "frame"));
        sample.found = parseDouble(columns, fields, "found") != 0.0;
        if (!sample.found)
            continue;
        sample.rawDeg = {
            parseDouble(columns, fields, "control_yaw_raw"),
            parseDouble(columns, fields, "control_pitch_raw"),
            parseDouble(columns, fields, "control_roll_raw")};
        sample.errPnpPx = parseDouble(columns, fields, "err_pnp_px");
        sample.ambiguous = parseDouble(columns, fields, "ambiguous") != 0.0;
        samples.push_back(sample);
    }
    if (samples.empty())
    {
        std::cerr << "CSV contains no selected target frames\n";
        return 1;
    }

    AngleKalmanOptions options;
    options.nisGateEnabled = nisGate;
    options.inflateMeasurementOnNis = inflateOnNis;
    options.nisThreshold = nisThreshold;
    for (double& value : options.accelerationVariance)
        value *= accelerationScale;
    for (double& value : options.measurementVariance)
        value *= measurementScale;
    AngleKalmanFilter kalman(options);
    LegacyAngleFilter legacy;

    MetricAccumulator legacyMetrics;
    MetricAccumulator kalmanMetrics;
    std::ofstream trace;
    if (!outputPath.empty())
    {
        trace.open(outputPath);
        trace << std::setprecision(9)
              << "frame,raw_yaw,raw_pitch,raw_roll,legacy_yaw,legacy_pitch,legacy_roll,"
                 "kalman_yaw,kalman_pitch,kalman_roll,kalman_yaw_rate,kalman_pitch_rate,"
                 "kalman_roll_rate,nis,accepted,rejected,noise_scale\n";
    }

    int previousFrame = -1;
    int rejectedUpdates = 0;
    int acceptedUpdates = 0;
    std::array<double, 3> previousRaw{};
    std::array<double, 3> previousLegacy{};
    std::array<double, 3> previousKalman{};
    bool havePrevious = false;
    const double defaultDt = 1.0 / fps;
    for (const FrameSample& sample : samples)
    {
        const int frameGap = previousFrame >= 0 ? sample.frame - previousFrame : 1;
        if (frameGap > 10)
        {
            legacy.reset();
            kalman.reset();
        }
        double dt = previousFrame >= 0 ? frameGap / fps : defaultDt;
        if (!(dt > 0.0) || dt > 0.2)
            dt = defaultDt;

        const std::array<double, 3> legacyAngle = legacy.update(sample.rawDeg, dt);

        std::array<double, 3> noiseScale = {1.0, 1.0, 1.0};
        if (adaptive)
        {
            const double errorScale = 1.0 + 0.75 * std::max(0.0, sample.errPnpPx - 1.0);
            noiseScale = {errorScale, errorScale, errorScale * 1.5};
            if (sample.ambiguous)
            {
                for (double& scale : noiseScale)
                    scale *= 4.0;
            }
        }

        kalman.predict(dt);
        const AngleKalmanUpdate update = kalman.update(sample.rawDeg, noiseScale);
        const auto kalmanAngle = kalman.anglesDeg();
        const auto kalmanRate = kalman.ratesDegPerSecond();
        if (update.rejected)
            ++rejectedUpdates;
        if (update.accepted)
            ++acceptedUpdates;

        addMetrics(legacyMetrics, sample.rawDeg, legacyAngle);
        addMetrics(kalmanMetrics, sample.rawDeg, kalmanAngle);
        if (havePrevious && frameGap == 1)
        {
            addDelta(legacyMetrics, previousLegacy, legacyAngle);
            addDelta(kalmanMetrics, previousKalman, kalmanAngle);
        }

        if (trace.is_open())
        {
            trace << sample.frame << ',' << sample.rawDeg[0] << ',' << sample.rawDeg[1]
                  << ',' << sample.rawDeg[2] << ',' << legacyAngle[0] << ','
                  << legacyAngle[1] << ',' << legacyAngle[2] << ',' << kalmanAngle[0]
                  << ',' << kalmanAngle[1] << ',' << kalmanAngle[2] << ','
                  << kalmanRate[0] << ',' << kalmanRate[1] << ',' << kalmanRate[2] << ','
                  << update.nis << ',' << (update.accepted ? 1 : 0) << ','
                  << (update.rejected ? 1 : 0) << ','
                  << update.noiseScaleUsed[0] << '\n';
        }

        previousRaw = sample.rawDeg;
        previousLegacy = legacyAngle;
        previousKalman = kalmanAngle;
        previousFrame = sample.frame;
        havePrevious = true;
    }

    std::cout << "input=" << inputPath << " total_rows=" << totalRows
              << " found=" << samples.size() << " fps=" << fps
              << " adaptive=" << (adaptive ? 1 : 0)
              << " nis_gate=" << (nisGate ? 1 : 0)
              << " inflate_nis=" << (inflateOnNis ? 1 : 0)
              << " nis_threshold=" << nisThreshold
              << " accel_scale=" << accelerationScale
              << " measurement_scale=" << measurementScale << '\n';
    std::cout << "six_state: accepted=" << acceptedUpdates
              << " rejected=" << rejectedUpdates << '\n';
    printMetrics("legacy_3x1d", legacyMetrics);
    printMetrics("six_state", kalmanMetrics);
    std::cout << "PASS: offline A/B completed\n";
    return 0;
}
