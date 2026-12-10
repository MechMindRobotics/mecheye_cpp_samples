// Query by default. Only --apply permits writes and capture; --save also persists.
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include "area_scan_3d_camera/PartitionRoi.h"

namespace {
using namespace mmind::eye;
struct Options {
    std::string ip, action, referenceFile = "partition_reference.pgm";
    bool apply = false, save = false;
    int x = 0, y = 0, width = 0, height = 0;
    double zMin = 0, zMax = 0;
};

void check(const ErrorStatus& status)
{
    if (!status.isOK()) throw std::runtime_error(status.errorDescription);
}

Options parse(int argc, char** argv)
{
    Options result;
    std::map<std::string, std::string> values;
    for (int i = 1; i < argc; ++i) {
        const std::string key = argv[i];
        if (key == "--apply") result.apply = true;
        else if (key == "--save") result.save = true;
        else if (key == "--ip" || key == "--action" || key == "--region" ||
                 key == "--z-min" || key == "--z-max" || key == "--reference-file") {
            if (++i == argc || !values.emplace(key, argv[i]).second)
                throw std::invalid_argument("Missing or repeated option: " + key);
        } else throw std::invalid_argument("Unknown option: " + key);
    }
    result.ip = values["--ip"];
    result.action = values["--action"];
    if (values.count("--reference-file")) result.referenceFile = values["--reference-file"];
    if (result.ip.empty()) throw std::invalid_argument("--ip is required");
    if (result.save && !result.apply) throw std::invalid_argument("--save requires --apply");
    if (!result.apply && (!result.action.empty() || values.count("--region") ||
                         values.count("--z-min") || values.count("--z-max")))
        throw std::invalid_argument("Editing options require --apply");
    if (!result.apply) return result;
    if (result.action != "rectangle" && result.action != "polygon" &&
        result.action != "disable" && result.action != "clear")
        throw std::invalid_argument("--apply requires --action rectangle|polygon|disable|clear");
    if (result.action == "disable" || result.action == "clear") return result;
    std::istringstream region(values["--region"]);
    char comma1 = 0, comma2 = 0, comma3 = 0;
    if (!(region >> result.x >> comma1 >> result.y >> comma2 >> result.width >> comma3 >> result.height) ||
        comma1 != ',' || comma2 != ',' || comma3 != ',' || !(region >> std::ws).eof() ||
        result.x < 0 || result.y < 0 || result.width < 64 || result.height < 64)
        throw std::invalid_argument("--region requires int32 x,y,width,height; x,y >= 0, width,height >= 64");
    const auto depth = [&values](const std::string& name) {
        if (!values.count(name)) throw std::invalid_argument("Explicit depth required: " + name);
        size_t end = 0;
        const auto value = std::stod(values.at(name), &end);
        if (end != values.at(name).size() || !std::isfinite(value))
            throw std::invalid_argument("Invalid depth: " + name);
        return value;
    };
    result.zMin = depth("--z-min"); result.zMax = depth("--z-max");
    if (!(0 < result.zMin && result.zMin < result.zMax && result.zMax <= 1000000))
        throw std::invalid_argument("Depths must satisfy 0 < z-min < z-max <= 1000000 mm");
    result.zMin = std::round(result.zMin * 1000) / 1000;
    result.zMax = std::round(result.zMax * 1000) / 1000;
    if (!(0 < result.zMin && result.zMin < result.zMax))
        throw std::invalid_argument("Depth interval collapses at 0.001 mm precision");
    return result;
}

bool same(const PartitionRoiConfiguration& lhs, const PartitionRoiConfiguration& rhs)
{
    if (lhs.scan3DPartitionProjection != rhs.scan3DPartitionProjection ||
        lhs.rois.size() != rhs.rois.size()) return false;
    for (size_t i = 0; i < lhs.rois.size(); ++i) {
        const auto& a = lhs.rois[i]; const auto& b = rhs.rois[i];
        if (a.shape != b.shape || a.x != b.x || a.y != b.y || a.width != b.width ||
            a.height != b.height || a.zMin != b.zMin || a.zMax != b.zMax ||
            a.vertices.size() != b.vertices.size()) return false;
        for (size_t j = 0; j < a.vertices.size(); ++j)
            if (a.vertices[j].x != b.vertices[j].x || a.vertices[j].y != b.vertices[j].y) return false;
    }
    return true;
}

void print(const PartitionRoiConfiguration& config)
{
    std::cout << "projection=" << config.scan3DPartitionProjection
              << " roiCount=" << config.rois.size() << '\n';
    for (const auto& roi : config.rois)
        std::cout << "  bounds=" << roi.x << ',' << roi.y << ',' << roi.width << ',' << roi.height
                  << " depth(mm)=" << roi.zMin << ',' << roi.zMax << " vertices=" << roi.vertices.size() << '\n';
}

void run(Camera& camera, const Options& options)
{
    PartitionRoiTool tool;
    PartitionRoiCapabilities caps;
    check(tool.getCapabilities(camera, caps));
    std::cout << "supported=" << caps.supported << " shapeVersion=" << caps.shapeVersion
              << " canonical=" << caps.canonicalWidth << 'x' << caps.canonicalHeight
              << " reference=" << caps.referenceSupported << " " << caps.reason << '\n';
    if (!caps.supported) {
        if (options.apply) throw std::runtime_error("Partition ROI unavailable: " + caps.reason);
        return;
    }
    PartitionRoiConfiguration config;
    check(tool.getConfiguration(camera, config));
    print(config);
    if (!options.apply) return;
    if (options.action == "rectangle" || options.action == "polygon") {
        if (!caps.referenceSupported || (options.action == "polygon" && !caps.polygonSupported))
            throw std::runtime_error("Required reference/shape capability is unavailable");
        PartitionRoiReferenceFrame reference;
        check(tool.captureReferenceFrame(camera, reference));
        if (int64_t(options.x) + options.width > reference.imageWidth ||
            int64_t(options.y) + options.height > reference.imageHeight)
            throw std::runtime_error("Region exceeds this reference frame");
        std::ofstream image(options.referenceFile, std::ios::binary);
        image << "P5\n" << reference.imageWidth << ' ' << reference.imageHeight << "\n255\n";
        image.write(reinterpret_cast<const char*>(reference.image.data()),
                    static_cast<std::streamsize>(reference.imageWidth) * reference.imageHeight);
        image.close();
        if (!image) throw std::runtime_error("Could not save reference image");
        // Transform boundaries with this exact frame's geometry, never with capture2D.
        const auto point = [&reference](int x, int y) {
            PartitionRoiReferencePoint mapped;
            if (!reference.imageBoundaryToCanonicalPoint(x, y, mapped))
                throw std::runtime_error("Region crosses the valid reference boundary");
            const auto pixel = [](double value) {
                const auto rounded = std::round(value);
                if (std::abs(value - rounded) > 1e-6 || rounded < 0 ||
                    rounded > std::numeric_limits<int>::max())
                    throw std::runtime_error("Boundary does not map to an integer canonical vertex");
                return static_cast<int>(rounded);
            };
            return PartitionRoiVertex(pixel(mapped.x), pixel(mapped.y));
        };
        const int right = options.x + options.width, bottom = options.y + options.height;
        const auto first = point(options.x, options.y), topRight = point(right, options.y);
        const auto last = point(right, bottom), bottomLeft = point(options.x, bottom);
        PartitionRoi roi;
        roi.x = std::min({first.x, topRight.x, last.x, bottomLeft.x});
        roi.y = std::min({first.y, topRight.y, last.y, bottomLeft.y});
        roi.width = std::max({first.x, topRight.x, last.x, bottomLeft.x}) - roi.x;
        roi.height = std::max({first.y, topRight.y, last.y, bottomLeft.y}) - roi.y;
        roi.zMin = options.zMin; roi.zMax = options.zMax;
        if (options.action == "polygon") {
            roi.shape = PartitionRoiShape::Polygon;
            const int middleX = options.x + options.width / 2, middleY = options.y + options.height / 2;
            roi.vertices = {first, point(options.x + options.width, options.y),
                point(options.x + options.width, middleY), point(middleX, middleY),
                point(middleX, options.y + options.height), point(options.x, options.y + options.height)};
        }
        config.rois = {roi}; // Replace the entire list with one rectangle or concave L.
        config.scan3DPartitionProjection = true;
    } else {
        config.scan3DPartitionProjection = false; // Preserve the configured ROIs.
        if (options.action == "clear") config.rois.clear();
    }
    check(tool.setConfiguration(camera, config)); // One full runtime snapshot; no persistence.
    std::cout << "Runtime configuration accepted; preparing patterns during capture3D...\n";
    Frame3D frame;
    check(camera.capture3D(frame));
    std::cout << "3D capture succeeded.\n";
    if (options.save) {
        check(camera.currentUserSet().saveAllParametersToDevice());
        std::cout << "Current user set persisted.\n";
    }
    PartitionRoiConfiguration actual;
    check(tool.getConfiguration(camera, actual));
    if (!same(config, actual)) throw std::runtime_error("Readback differs; another client/user-set switch may have intervened");
    std::cout << "Readback verified.\n";
    print(actual);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc == 2 && std::string(argv[1]) == "--help") {
        std::cout << "PartitionRoi --ip IP [--apply --action rectangle|polygon|disable|clear]\n"
                     "  [--region x,y,width,height --z-min MM --z-max MM]\n"
                     "  [--save] [--reference-file FILE.pgm]\n"
                     "--ip alone queries only. Geometry actions require region and explicit depths.\n";
        return 0;
    }
    Options options;
    try { options = parse(argc, argv); }
    catch (const std::exception& error) { std::cerr << error.what() << '\n'; return 2; }
    mmind::eye::Camera camera;
    try {
        check(camera.connect(options.ip));
        run(camera, options);
        camera.disconnect();
        return 0;
    } catch (const std::exception& error) {
        camera.disconnect();
        std::cerr << error.what() << "\nFailure does not imply rollback; query before retrying.\n";
        return 1;
    }
}
