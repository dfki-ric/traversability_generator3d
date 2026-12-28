#define BOOST_TEST_MODULE TravgenFromPlyTestModule
#include <boost/test/included/unit_test.hpp>
#include <boost/filesystem.hpp>

#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <sys/wait.h>

#include <pcl/io/ply_io.h>

#include "traversability_generator3d/TraversabilityGenerator3d.hpp"

// The command travgen3d_from_ply against the library called directly, on a small constructed map.

using namespace traversability_generator3d;
namespace fs = boost::filesystem;

namespace
{
const char* const CONFIG = R"(
mls: {gapSize: 1.0, thickness: 0.25, updateModel: ':SLOPE', resolution: 0.2, min_x: -1.0, max_x: 13.0, min_y: -1.0, max_y: 13.0}
travConfig: {maxStepHeight: 0.25, maxSlope: 0.45, minTraversablePercentage: 0.4, robotHeight: 0.5, robotSizeX: 1.1,
             robotSizeY: 0.7, gridResolution: 0.1, slopeMetric: ':NONE', enableInclineLimitting: false}
)";
const std::vector<Eigen::Vector3d> STARTS = {{0.8, 5.0, 0.0}, {3.0, 9.0, 2.5}};  // on the floor and on the upper floor

TraversabilityConfig travConfig()
{
    TraversabilityConfig c;
    c.maxStepHeight = 0.25;
    c.maxSlope = 0.45;
    c.minTraversablePercentage = 0.4;
    c.robotHeight = 0.5;
    c.robotSizeX = 1.1;
    c.robotSizeY = 0.7;
    c.gridResolution = 0.1;
    return c;
}

bool inside(double x, double y, double x0, double x1, double y0, double y1)
{
    return x >= x0 && x <= x1 && y >= y0 && y <= y1;
}

/** Floor of 12 m x 12 m with a step of 0.15 m, one of 0.5 m, a ramp of 45 degrees and a second floor 2.5 m above. */
pcl::PointCloud<pcl::PointXYZ> constructedMap()
{
    pcl::PointCloud<pcl::PointXYZ> cloud;
    for (int i = 0; i < 240; i++)
    {
        for (int j = 0; j < 240; j++)
        {
            const double x = 0.025 + 0.05 * i, y = 0.025 + 0.05 * j;
            double z = 0.0;
            if (inside(x, y, 1, 3, 1, 3))
                z = 0.15;
            else if (inside(x, y, 5, 7, 1, 3))
                z = 0.5;
            else if (inside(x, y, 9, 11, 1, 3))
                z = x - 9;
            cloud.push_back(pcl::PointXYZ(x, y, z));
            if (inside(x, y, 1, 5, 7, 11))
                cloud.push_back(pcl::PointXYZ(x, y, 2.5));
        }
    }
    return cloud;
}

typedef std::vector<float> Row;

struct Output
{
    std::map<std::string, std::string> comments;
    std::vector<Row> patches, cells;  // type and cause are the last two values of a cell
};

Output readOutput(const fs::path& path)
{
    std::ifstream in(path.string(), std::ios::binary);
    Output result;
    size_t patches = 0, cells = 0;
    std::string line;
    while (std::getline(in, line) && line != "end_header")
    {
        std::istringstream words(line);
        std::string kind, name, value;
        words >> kind >> name;
        std::getline(words >> std::ws, value);
        if (kind == "comment")
            result.comments[name] = value;
        if (kind == "element")
            (name == "mls_patch" ? patches : cells) = std::stoul(value);
    }
    const auto floats = [&in](size_t count) {
        Row row(count);
        in.read(reinterpret_cast<char*>(row.data()), count * sizeof(float));  // the test runs on little endian only
        return row;
    };
    for (size_t i = 0; i < patches; i++)
        result.patches.push_back(floats(11));
    for (size_t i = 0; i < cells; i++)
    {
        Row row = floats(4);
        row.push_back(in.get());
        row.push_back(in.get());
        result.cells.push_back(row);
    }
    BOOST_REQUIRE(in);
    BOOST_CHECK_EQUAL(in.peek(), std::ifstream::traits_type::eof());
    return result;
}

std::string content(const fs::path& path)
{
    std::ifstream in(path.string(), std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
}

struct Fixture
{
    fs::path folder = fs::temp_directory_path() / fs::unique_path("travgen3d_from_ply-%%%%%%%%");
    pcl::PointCloud<pcl::PointXYZ> cloud = constructedMap();

    Fixture()
    {
        fs::create_directories(folder);
        pcl::io::savePLYFileBinary((folder / "cloud.ply").string(), cloud);
        std::ofstream((folder / "config.yaml").string()) << CONFIG;
        std::ofstream starts((folder / "starts.txt").string());
        for (const auto& p : STARTS)
            starts << p.transpose() << "\n";
    }
    ~Fixture() { fs::remove_all(folder); }

    int run(const std::string& output, const std::string& more = "", const std::string& config = "config.yaml")
    {
        const std::string f = folder.string() + "/";
        const std::string command = std::string("env -u DISPLAY ") + TRAVGEN3D_FROM_PLY + " --config " + f + config + " --starts " +
            f + "starts.txt " + more + " " + f + "cloud.ply " + f + output + " > " + f + "log.txt 2>&1";
        const int status = std::system(command.c_str());
        return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    }

    /** Type of the cell at a position */
    static NodeType typeAt(const Output& out, double x, double y, double z)
    {
        for (const Row& c : out.cells)
            if (std::abs(c[0] - x) < 0.051 && std::abs(c[1] - y) < 0.051 && std::abs(c[2] - z) < 0.1)
                return static_cast<NodeType>(int(c[4]));
        return UNSET;
    }

    /** Does the floor in front of something that starts at x end with an obstacle, less than a robot length before it? */
    static bool obstacleBefore(const Output& out, double x, int cause = -1)
    {
        float last = -1.0;
        const Row* end = nullptr;
        for (const Row& c : out.cells)
            if (std::abs(c[1] - 2.0) < 0.051 && std::abs(c[2]) < 0.2 && c[0] < x && c[0] > last)
            {
                last = c[0];
                end = &c;
            }
        return end && last > x - 1.1 && (*end)[4] == OBSTACLE && (cause < 0 || (*end)[5] == cause);
    }
};
}

BOOST_FIXTURE_TEST_CASE(same_maps_as_the_library, Fixture)
{
    BOOST_REQUIRE_EQUAL(run("out.ply"), 0);
    const Output out = readOutput(folder / "out.ply");

    maps::grid::MLSConfig mlsConfig;
    mlsConfig.gapSize = 1.0;
    mlsConfig.thickness = 0.25;
    mlsConfig.updateModel = maps::grid::MLSConfig::SLOPE;
    auto mls = std::make_shared<maps::grid::MLSMapSloped>(maps::grid::Vector2ui(70, 70), maps::grid::Vector2d(0.2, 0.2), mlsConfig);
    mls->translate(Eigen::Vector3d(-1.0, -1.0, 0.0));
    mls->mergePointCloud(cloud, base::Transform3d::Identity());
    TraversabilityGenerator3d generator(travConfig());
    generator.setMLSGrid(mls);
    generator.expandAll(STARTS);

    std::vector<Row> patches, cells;
    size_t twoFloors = 0;
    for (size_t y = 0; y < 70; y++)
        for (size_t x = 0; x < 70; x++)
        {
            Eigen::Vector3d pos;
            mls->fromGrid(maps::grid::Index(x, y), pos);
            twoFloors += mls->at(maps::grid::Index(x, y)).size() == 2;
            for (const auto& p : mls->at(maps::grid::Index(x, y)))
                patches.push_back({float(pos.x()), float(pos.y()), float(pos.x() + p.getCenter().x()),
                                   float(pos.y() + p.getCenter().y()), p.getCenter().z(), p.getBottom(), p.getTop(), p.getNormal().x(),
                                   p.getNormal().y(), p.getNormal().z(), float(p.getNumberOfMeasurements())});
        }
    for (const auto& level : generator.getTraversabilityMap())
        for (const TravGenNode* node : level)
        {
            const Eigen::Vector3d pos = node->getPosition(generator.getTraversabilityMap());
            const auto& data = node->getUserData();
            cells.push_back({float(pos.x()), float(pos.y()), float(pos.z()), float(data.slope), float(data.nodeType), float(data.obstacleCause)});
        }
    BOOST_CHECK(out.patches == patches);
    BOOST_CHECK(out.cells == cells);
    BOOST_CHECK_EQUAL(twoFloors, 400);  // 4 m x 4 m
    BOOST_CHECK_GT(cells.size(), 10000);
    BOOST_CHECK_EQUAL(out.comments.at("points"), std::to_string(cloud.size()));
    BOOST_CHECK_EQUAL(out.comments.at("points_outside"), "0");
    BOOST_CHECK_EQUAL(out.comments.at("travConfig.robotSizeX"), "1.1");
}

BOOST_FIXTURE_TEST_CASE(types_on_the_constructed_map, Fixture)
{
    BOOST_REQUIRE_EQUAL(run("out.ply", "--threads 4"), 0);
    const Output out = readOutput(folder / "out.ply");
    BOOST_CHECK_EQUAL(typeAt(out, 4.0, 5.0, 0.0), TRAVERSABLE);          // floor
    BOOST_CHECK_EQUAL(typeAt(out, 2.0, 2.0, 0.15), TRAVERSABLE);         // on the step of 0.15 m
    BOOST_CHECK_EQUAL(typeAt(out, 2.0, 1.0, 0.075), TRAVERSABLE);        // on its edge
    BOOST_CHECK(obstacleBefore(out, 5.0, STEP_HEIGHT));                   // the step of 0.5 m
    BOOST_CHECK_EQUAL(typeAt(out, 6.0, 2.0, 0.5), UNSET);                // not reachable, so there is no cell
    BOOST_CHECK(obstacleBefore(out, 9.0));                               // the ramp of 45 degrees
    BOOST_CHECK_EQUAL(typeAt(out, 10.0, 2.0, 1.0), UNSET);
    BOOST_CHECK_EQUAL(typeAt(out, 3.0, 9.0, 0.0), TRAVERSABLE);          // below the upper floor
    BOOST_CHECK_EQUAL(typeAt(out, 3.0, 9.0, 2.5), TRAVERSABLE);          // on the upper floor
}

BOOST_FIXTURE_TEST_CASE(same_input_gives_the_same_file, Fixture)
{
    BOOST_REQUIRE_EQUAL(run("first.ply"), 0);
    BOOST_REQUIRE_EQUAL(run("second.ply"), 0);
    BOOST_REQUIRE_EQUAL(run("threads.ply", "--threads 4"), 0);
    BOOST_CHECK(content(folder / "first.ply") == content(folder / "second.ply"));
    BOOST_CHECK(content(folder / "first.ply") == content(folder / "threads.ply"));
}

BOOST_FIXTURE_TEST_CASE(points_outside_of_the_bounds_are_counted, Fixture)
{
    std::ofstream((folder / "small.yaml").string()) << "mls: {resolution: 0.2, min_x: 0, max_x: 6, min_y: 0, max_y: 12}\n";
    BOOST_REQUIRE_EQUAL(run("out.ply", "", "small.yaml"), 0);
    BOOST_CHECK_EQUAL(readOutput(folder / "out.ply").comments.at("points_outside"), std::to_string(120 * 240));
    std::ofstream((folder / "none.yaml").string()) << "travConfig: {gridResolution: 0.2}\n";  // bounding box of the cloud
    BOOST_REQUIRE_EQUAL(run("out.ply", "", "none.yaml"), 0);
    BOOST_CHECK_EQUAL(readOutput(folder / "out.ply").comments.at("points_outside"), "0");
}

BOOST_FIXTURE_TEST_CASE(wrong_input_is_an_error, Fixture)
{
    const std::vector<std::string> wrong = {
        "travConfig: {maxSlop: 0.4}", "travConfig: {maxSlope: steep}", "other: {}", "mls: {min_x: 0}", "mls: {updateModel: KALMAN}",
        "travConfig: {gridResolution: 0}", "travConfig: {slopeMetric: ':STEEP'}"};
    for (const std::string& text : wrong)
    {
        std::ofstream((folder / "wrong.yaml").string()) << text << "\n";
        BOOST_CHECK_MESSAGE(run("out.ply", "", "wrong.yaml") == 1, text);
        BOOST_CHECK(!fs::exists(folder / "out.ply"));
    }
    BOOST_CHECK_EQUAL(run("out.ply", "--unknown"), 2);
    BOOST_CHECK_EQUAL(run("out.ply", "--threads x"), 2);
    std::ofstream((folder / "starts.txt").string()) << "1 2\n";
    BOOST_CHECK_EQUAL(run("out.ply"), 1);
}
