/**
 * @file travgen3d_from_ply.cpp
 * @brief Command without GUI: builds the MLS of a point cloud and the traversability map on it, and writes both to one file.
 *
 * The output is a binary PLY file with two elements, "mls_patch" and "traversability_cell". The same input always gives the
 * same file. See printUsage() for the input.
 */

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/common/common.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_types.h>
#include <yaml-cpp/yaml.h>

#include <maps/grid/MLSMap.hpp>
#include <traversability_generator3d/TraversabilityGenerator3d.hpp>

using namespace traversability_generator3d;

namespace
{
typedef TraversabilityGenerator3d::MLGrid MLGrid;
typedef std::map<std::string, std::function<void(const YAML::Node&)>> Setters;

void printUsage(std::ostream& out, const std::string& name)
{
    out << "Usage: " << name << " --config FILE --starts FILE [--threads N] CLOUD.ply OUTPUT.ply\n\n"
        "Builds the MLS (multi-level surface map) of a point cloud and the traversability map on it.\n\n"
        "  --config FILE   YAML file with two optional sections. Missing values keep the defaults of the library:\n"
        "                    mls:         gapSize, thickness, resolution (default: gridResolution) and min_x, max_x,\n"
        "                                 min_y, max_y (all or none, default: the bounding box of the cloud)\n"
        "                    travConfig:  the members of TraversabilityConfig\n"
        "  --starts FILE   text file with one start position \"x y z\" per line, ON THE GROUND (distToGround is not\n"
        "                  subtracted). The map grows from each of them\n"
        "  --threads N     threads for the expansion, instead of travConfig.numThreads. Does not change the result\n\n"
        "The output is a binary PLY file with the elements mls_patch and traversability_cell. The settings and the numbers\n"
        "of the node types and obstacle causes are in the comments of its header.\n";
}

template <typename T>
std::function<void(const YAML::Node&)> into(T& target)
{
    return [&target](const YAML::Node& node) { target = node.as<T>(); };
}

/** Apply a section of the settings. An unknown name is an error, so that a misspelled setting is not ignored. */
void apply(const YAML::Node& section, const std::string& name, const Setters& setters)
{
    if (!section)
        return;
    if (!section.IsMap())
        throw std::runtime_error(name + " has to be a map of names and values");
    for (const auto& entry : section)
    {
        const std::string key = entry.first.as<std::string>();
        const auto setter = setters.find(key);
        if (setter == setters.end())
            throw std::runtime_error("unknown setting " + name + "." + key);
        try
        {
            setter->second(entry.second);
        }
        catch (const YAML::Exception&)
        {
            throw std::runtime_error("invalid value of " + name + "." + key);
        }
    }
}

/** Enum value without the leading colon that Rock configuration files have. */
std::string symbol(const YAML::Node& node)
{
    const std::string text = node.as<std::string>();
    return !text.empty() && text[0] == ':' ? text.substr(1) : text;
}

const std::map<std::string, SlopeMetric> slopeMetrics = {
    {"AVG_SLOPE", AVG_SLOPE}, {"MAX_SLOPE", MAX_SLOPE}, {"TRIANGLE_SLOPE", TRIANGLE_SLOPE}, {"NONE", NONE}};

struct Settings
{
    maps::grid::MLSConfig mls;
    double resolution = 0.0;
    double unset = std::numeric_limits<double>::quiet_NaN();
    double minX = unset, maxX = unset, minY = unset, maxY = unset;
    TraversabilityConfig trav;
};

void readSettings(const std::string& path, Settings& s)
{
    s.mls.updateModel = maps::grid::MLSConfig::SLOPE;
    const YAML::Node file = YAML::LoadFile(path);
    if (!file.IsNull() && !file.IsMap())
        throw std::runtime_error("the settings have to be a map with the sections mls and travConfig");
    for (const auto& entry : file)
    {
        const std::string key = entry.first.as<std::string>();
        if (key != "mls" && key != "travConfig")
            throw std::runtime_error("unknown section " + key);
    }
    apply(file["mls"], "mls", {
        {"gapSize", into(s.mls.gapSize)}, {"thickness", into(s.mls.thickness)}, {"useColor", into(s.mls.useColor)},
        {"useNegativeInformation", into(s.mls.useNegativeInformation)},
        {"updateModel", [](const YAML::Node& node) {
            if (symbol(node) != "SLOPE")
                throw std::runtime_error("mls.updateModel has to be SLOPE, the generator supports no other model"); }},
        {"resolution", into(s.resolution)}, {"min_x", into(s.minX)}, {"max_x", into(s.maxX)}, {"min_y", into(s.minY)},
        {"max_y", into(s.maxY)}});
    TraversabilityConfig& c = s.trav;
    apply(file["travConfig"], "travConfig", {
        {"maxStepHeight", into(c.maxStepHeight)}, {"maxSlope", into(c.maxSlope)},
        {"inclineLimittingMinSlope", into(c.inclineLimittingMinSlope)}, {"inclineLimittingLimit", into(c.inclineLimittingLimit)},
        {"costFunctionDist", into(c.costFunctionDist)}, {"minTraversablePercentage", into(c.minTraversablePercentage)},
        {"robotHeight", into(c.robotHeight)}, {"robotSizeX", into(c.robotSizeX)}, {"robotSizeY", into(c.robotSizeY)},
        {"footprintOffsetX", into(c.footprintOffsetX)}, {"distToGround", into(c.distToGround)},
        {"slopeMetricScale", into(c.slopeMetricScale)},
        {"slopeMetric", [&c](const YAML::Node& node) {
            const auto metric = slopeMetrics.find(symbol(node));
            if (metric == slopeMetrics.end())
                throw std::runtime_error("invalid value of travConfig.slopeMetric");
            c.slopeMetric = metric->second; }},
        {"gridResolution", into(c.gridResolution)}, {"initialPatchVariance", into(c.initialPatchVariance)},
        {"obstacleInflationMultiplier", into(c.obstacleInflationMultiplier)},
        {"partiallyTraversableMultiplier", into(c.partiallyTraversableMultiplier)},
        {"allowForwardDownhill", into(c.allowForwardDownhill)}, {"enableInclineLimitting", into(c.enableInclineLimitting)},
        {"useSoilInformation", into(c.useSoilInformation)}, {"traverseSand", into(c.traverseSand)},
        {"traverseRocks", into(c.traverseRocks)}, {"traverseGravel", into(c.traverseGravel)},
        {"traverseConcrete", into(c.traverseConcrete)}, {"articulatedSuspension", into(c.articulatedSuspension)},
        {"numYawSamples", into(c.numYawSamples)}, {"numThreads", into(c.numThreads)}});
    if (s.resolution == 0.0)
        s.resolution = c.gridResolution;
    if (!(s.resolution > 0.0) || !(c.gridResolution > 0.0))
        throw std::runtime_error("the resolutions have to be larger than 0");
    const int bounds = std::isfinite(s.minX) + std::isfinite(s.maxX) + std::isfinite(s.minY) + std::isfinite(s.maxY);
    if (bounds != 0 && bounds != 4)
        throw std::runtime_error("mls needs all of min_x, max_x, min_y and max_y, or none");
    if (bounds == 4 && (s.maxX - s.minX < s.resolution || s.maxY - s.minY < s.resolution))
        throw std::runtime_error("the bounds of the mls are smaller than a cell");
}

std::vector<Eigen::Vector3d> readStarts(const std::string& path)
{
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("cannot read " + path);
    std::vector<Eigen::Vector3d> starts;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.find_first_not_of(" \t\r") == std::string::npos)
            continue;
        std::istringstream words(line);
        Eigen::Vector3d p;
        std::string rest;
        if (!(words >> p.x() >> p.y() >> p.z()) || words >> rest || !p.allFinite())
            throw std::runtime_error(path + ": expected \"x y z\", found \"" + line + "\"");
        starts.push_back(p);
    }
    if (starts.empty())
        throw std::runtime_error(path + " has no start position");
    return starts;
}

std::shared_ptr<MLGrid> buildMls(const pcl::PointCloud<pcl::PointXYZ>& cloud, const Settings& s)
{
    const double res = s.resolution;
    maps::grid::Vector2ui cells;
    Eigen::Vector3d offset;
    if (std::isfinite(s.minX))
    {
        cells = maps::grid::Vector2ui((s.maxX - s.minX) / res, (s.maxY - s.minY) / res);
        offset << s.minX, s.minY, 0.0;
    }
    else
    {
        // Half a cell of margin around the cloud, as in the GUI
        pcl::PointXYZ low, high;
        pcl::getMinMax3D(cloud, low, high);
        cells = maps::grid::Vector2ui((high.x - low.x) / res + 2, (high.y - low.y) / res + 2);
        offset << low.x - 0.5 * res, low.y - 0.5 * res, 0.0;
    }
    auto mls = std::make_shared<MLGrid>(cells, maps::grid::Vector2d(res, res), s.mls);
    mls->translate(offset);
    mls->setNoThrow(); // points outside of the bounds are left out, the caller counts them
    mls->mergePointCloud(cloud, base::Transform3d::Identity());
    return mls;
}

/** Rows of a PLY element, little endian. */
class Rows
{
    std::string bytes;
    size_t count = 0;

public:
    void add(std::initializer_list<double> floats, std::initializer_list<int> small)
    {
        for (const double value : floats)
        {
            const float f = static_cast<float>(value);
            uint32_t bits;
            std::memcpy(&bits, &f, sizeof(bits));
            for (int shift = 0; shift < 32; shift += 8)
                bytes.push_back(static_cast<char>((bits >> shift) & 0xff));
        }
        for (const int value : small)
            bytes.push_back(static_cast<char>(value));
        count++;
    }
    size_t size() const { return count; }
    const std::string& data() const { return bytes; }
};

void write(const std::string& path, const Settings& s, const MLGrid& mls, const TraversabilityGenerator3d& generator,
           size_t points, size_t outside, size_t starts)
{
    Rows patches, cells;
    for (size_t y = 0; y < mls.getNumCells().y(); y++)
    {
        for (size_t x = 0; x < mls.getNumCells().x(); x++)
        {
            const maps::grid::Index idx(x, y);
            Eigen::Vector3d pos;
            mls.fromGrid(idx, pos);
            for (const auto& patch : mls.at(idx))
            {
                const Eigen::Vector3f normal = patch.getNormal();
                const Eigen::Vector3f mean = patch.getCenter(); // relative to the centre of the cell
                patches.add({pos.x(), pos.y(), pos.x() + mean.x(), pos.y() + mean.y(), mean.z(), patch.getBottom(), patch.getTop(), normal.x(), normal.y(),
                             normal.z(), static_cast<double>(patch.getNumberOfMeasurements())}, {});
            }
        }
    }
    const auto& travMap = generator.getTraversabilityMap();
    for (const auto& level : travMap)
    {
        for (const TravGenNode* node : level)
        {
            const Eigen::Vector3d pos = node->getPosition(travMap);
            const TravGenTrackingData& data = node->getUserData();
            cells.add({pos.x(), pos.y(), pos.z(), data.slope}, {data.nodeType, data.obstacleCause});
        }
    }

    std::ostringstream header;
    header.precision(10);
    const TraversabilityConfig& c = s.trav;
    std::string metric;
    for (const auto& entry : slopeMetrics)
        if (entry.second == c.slopeMetric)
            metric = entry.first;
    header << "ply\nformat binary_little_endian 1.0\n"
           << "comment made by travgen3d_from_ply\n"
           << "comment points " << points << "\ncomment points_outside " << outside << "\ncomment starts " << starts << "\n"
           << "comment mls.gapSize " << s.mls.gapSize << "\ncomment mls.thickness " << s.mls.thickness
           << "\ncomment mls.updateModel SLOPE\ncomment mls.resolution " << s.resolution << "\n"
           << "comment mls.min_x " << mls.getLocalFrame().inverse(Eigen::Isometry).translation().x()
           << "\ncomment mls.min_y " << mls.getLocalFrame().inverse(Eigen::Isometry).translation().y()
           << "\ncomment mls.cells_x " << mls.getNumCells().x() << "\ncomment mls.cells_y " << mls.getNumCells().y() << "\n";
    // The number of threads is left out, because it does not change the result
    const std::vector<std::pair<std::string, double>> values = {
        {"maxStepHeight", c.maxStepHeight}, {"maxSlope", c.maxSlope}, {"inclineLimittingMinSlope", c.inclineLimittingMinSlope},
        {"inclineLimittingLimit", c.inclineLimittingLimit}, {"costFunctionDist", c.costFunctionDist},
        {"minTraversablePercentage", c.minTraversablePercentage}, {"robotHeight", c.robotHeight}, {"robotSizeX", c.robotSizeX},
        {"robotSizeY", c.robotSizeY}, {"footprintOffsetX", c.footprintOffsetX}, {"distToGround", c.distToGround},
        {"slopeMetricScale", c.slopeMetricScale}, {"gridResolution", c.gridResolution},
        {"initialPatchVariance", c.initialPatchVariance}, {"obstacleInflationMultiplier", c.obstacleInflationMultiplier},
        {"partiallyTraversableMultiplier", c.partiallyTraversableMultiplier}, {"numYawSamples", double(c.numYawSamples)}};
    for (const auto& value : values)
        header << "comment travConfig." << value.first << " " << value.second << "\n";
    const std::vector<std::pair<std::string, bool>> flags = {
        {"allowForwardDownhill", c.allowForwardDownhill}, {"enableInclineLimitting", c.enableInclineLimitting},
        {"useSoilInformation", c.useSoilInformation}, {"traverseSand", c.traverseSand}, {"traverseRocks", c.traverseRocks},
        {"traverseGravel", c.traverseGravel}, {"traverseConcrete", c.traverseConcrete},
        {"articulatedSuspension", c.articulatedSuspension}};
    for (const auto& flag : flags)
        header << "comment travConfig." << flag.first << " " << (flag.second ? "true" : "false") << "\n";
    header << "comment travConfig.slopeMetric " << metric << "\ncomment type";
    for (int type = OBSTACLE; type <= PARTIALLY_TRAVERSABLE; type++)
        header << " " << type << "=" << static_cast<NodeType>(type);
    header << "\ncomment cause 0=NONE 1=UNMEASURED 2=STEEP_SLOPE 3=STEP_HEIGHT 4=INCLINE_LIMIT 5=NO_SAFE_YAW 6=MAP_BOUNDARY\n"
           << "comment mls_patch: x, y centre of the cell; mean position, height range (bottom, top) and normal of its points\n"
           << "element mls_patch " << patches.size() << "\n";
    for (const char* name : {"x", "y", "mean_x", "mean_y", "mean_z", "bottom", "top", "nx", "ny", "nz", "points"})
        header << "property float " << name << "\n";
    header << "comment traversability_cell: slope in rad\n"
           << "element traversability_cell " << cells.size() << "\n";
    for (const char* name : {"x", "y", "z", "slope"})
        header << "property float " << name << "\n";
    header << "property uchar type\nproperty uchar cause\nend_header\n";

    std::ofstream out(path, std::ios::binary);
    out << header.str() << patches.data() << cells.data();
    out.close();
    if (!out)
        throw std::runtime_error("cannot write " + path);
    std::cout << path << ": " << patches.size() << " MLS patches, " << cells.size() << " traversability cells from "
              << points - outside << " of " << points << " points" << std::endl;
}

int run(int argc, char** argv)
{
    std::string config, startFile;
    std::vector<std::string> files;
    int threads = -1;
    for (int i = 1; i < argc; i++)
    {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help")
        {
            printUsage(std::cout, argv[0]);
            return 0;
        }
        if (arg == "--config" || arg == "--starts" || arg == "--threads")
        {
            if (++i >= argc)
                throw std::invalid_argument(arg + " needs a value");
            if (arg == "--config")
                config = argv[i];
            else if (arg == "--starts")
                startFile = argv[i];
            else
            {
                char* end = nullptr;
                const long value = std::strtol(argv[i], &end, 10);
                if (end == argv[i] || *end || value < 0 || value > 1024)
                    throw std::invalid_argument("--threads needs a number from 0 to 1024");
                threads = static_cast<int>(value);
            }
        }
        else if (arg.size() > 1 && arg[0] == '-')
            throw std::invalid_argument("unknown option " + arg);
        else
            files.push_back(arg);
    }
    if (files.size() != 2 || config.empty() || startFile.empty())
        throw std::invalid_argument("a cloud, an output file, --config and --starts are needed");

    Settings settings;
    readSettings(config, settings);
    if (threads >= 0)
        settings.trav.numThreads = threads;
    const std::vector<Eigen::Vector3d> starts = readStarts(startFile);

    pcl::PointCloud<pcl::PointXYZ> all, cloud;
    if (pcl::io::loadPLYFile(files[0], all) < 0)
        throw std::runtime_error("cannot read " + files[0]);
    for (const auto& p : all)
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
            cloud.push_back(p);
    if (cloud.empty())
        throw std::runtime_error(files[0] + " has no points");

    std::shared_ptr<MLGrid> mls = buildMls(cloud, settings);
    size_t outside = 0;
    for (const auto& p : cloud)
    {
        maps::grid::Index idx;
        outside += !mls->toGrid(p.getVector3fMap().cast<double>(), idx);
    }
    TraversabilityGenerator3d generator(settings.trav);
    generator.setMLSGrid(mls);
    generator.expandAll(starts);
    write(files[1], settings, *mls, generator, cloud.size(), outside, starts.size());
    return 0;
}
}

int main(int argc, char** argv)
{
    try
    {
        return run(argc, argv);
    }
    catch (const std::invalid_argument& e)
    {
        std::cerr << "Error: " << e.what() << "\n\n";
        printUsage(std::cerr, argv[0]);
        return 2;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
}
