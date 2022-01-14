"""
Copyright (c) 2019, NVIDIA CORPORATION. All rights reserved.

NVIDIA CORPORATION and its licensors retain all intellectual property
and proprietary rights in and to this software, related documentation
and any modifications thereto. Any use, reproduction, disclosure or
distribution of this software and related documentation without an express
license agreement from NVIDIA CORPORATION is strictly prohibited.
"""

load("//bzl:module.bzl", "isaac_app", "isaac_cc_module")
load("//bzl:py.bzl", "isaac_py_app")

# The Walet Ceklok components
isaac_cc_module(
    name = "walet_ceklok_components",
    srcs = [
        "EventMaker.cpp",
        "FeatureExtractor.cpp",
        "ImageStorer.cpp",

        # Trackers
        "helpers/Hungarian.cpp",
        "helpers/counter_helper.cpp",
        "helpers/tensorrt_helper.cpp",
        "helpers/wifi_helper.cpp",
        "Tracker.cpp",

        "utils.cpp",
    ],
    hdrs = [
        "EventMaker.hpp",
        "FeatureExtractor.hpp",
        "ImageStorer.hpp",

        # Trackers
        "helpers/Hungarian.hpp",
        "helpers/counter_helper.hpp",
        "helpers/tensorrt_helper.hpp",
        "helpers/wifi_helper.hpp",
        "Tracker.hpp",

        "utils.hpp",
        "common_definitions.hpp",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//third_party:opencv",
        "@boost//:filesystem",
        "@com_nvidia_isaac_engine//engine/core/image",
        "@com_nvidia_isaac_engine//engine/core/math",
        "@com_nvidia_isaac_engine//engine/core/tensor",
        "@com_nvidia_isaac_engine//engine/gems/sight",
    ],
)


"""
The main isaac app
"""
isaac_py_app(
    name = "walet_ceklok",
    srcs = [
        "__init__.py",
        "walet_ceklok.py",
    ],
    data = [
        "walet_ceklok.app.json",
        "//apps:py_init",
        "py_init",
    ],
    modules = [
        "deepstream",
        "sight",
        "viewers",
        "//apps/walet_ceklok:walet_ceklok_components",
    ],
    deps = [
        "//packages/pyalice",
    ],
)

filegroup(
    name = "py_init",
    data = ["__init__.py"],
    visibility = ["//visibility:public"],
)
