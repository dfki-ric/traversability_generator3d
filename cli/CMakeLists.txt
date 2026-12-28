# Command without GUI: point cloud (PLY) -> MLS and traversability map in one file. Needs neither Qt nor a display.
find_package(yaml-cpp REQUIRED)
find_package(PCL 1.10 REQUIRED COMPONENTS common io)
if("${PCL_VERSION_MAJOR}.${PCL_VERSION_MINOR}" VERSION_LESS 1.14)
    set(PCL_VERSION_SUFFIX "-${PCL_VERSION_MAJOR}.${PCL_VERSION_MINOR}")
endif()

rock_executable(travgen3d_from_ply
    SOURCES travgen3d_from_ply.cpp
    DEPS traversability_generator3d
    LIBS yaml-cpp
    DEPS_PKGCONFIG
        base-types
        maps
        pcl_common${PCL_VERSION_SUFFIX}
        pcl_io${PCL_VERSION_SUFFIX}
)
