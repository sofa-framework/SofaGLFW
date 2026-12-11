# Generates the pybind11 bindings of the Dear ImGui API used by SofaImGui (module SofaImGui.imgui).
#
# The bindings are generated with litgen (https://pthom.github.io/litgen/), with options adapted from
# ImGui Bundle (MIT License - Copyright (c) 2021-2026 Pascal Thomet - https://github.com/pthom/imgui_bundle).
#
# Scope: the immediate-mode API (functions of the ImGui namespace, from imgui.h and misc/cpp/imgui_stdlib.h),
# the enums, ImVec2 and ImVec4. The other structs (ImGuiIO, ImGuiStyle, ImDrawList, ImFont...) are not bound,
# and neither are the functions which use them.
#
# The generated files are committed: regenerate them only when the version of imgui fetched by
# SofaImGui/CMakeLists.txt changes, or when the options below change.
#
# Usage (Python >= 3.10):
#     python -m pip install -r requirements.txt
#     python generate_imgui.py <imgui source dir>
# where <imgui source dir> is the directory fetched by CMake, i.e. the value of imgui_SOURCE_DIR in CMakeCache.txt
# (usually <build>/external_directories/fetched/imgui).

import argparse
import os
import re
import sys

import litgen
from litgen import LitgenOptions
from litgen.internal import cpp_to_python
from codemanip import code_utils
from codemanip.code_replacements import RegexReplacementList
from srcmlcpp.srcmlcpp_options import WarningType

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
BINDINGS_DIR = os.path.dirname(THIS_DIR)
OUTPUT_CPP = os.path.join(BINDINGS_DIR, "src", "generated", "pybind_imgui.cpp")
OUTPUT_PYI = os.path.join(BINDINGS_DIR, "src", "generated", "imgui.pyi")
EXPECTED_IMGUI_VERSION = "1.91.8"


def join_regex(parts: list[str]) -> str:
    return "|".join(parts)


def preprocess_imgui_code(code: str) -> str:
    """Remove or fix the macros which srcML cannot parse."""
    new_code = code
    new_code = re.sub(r"IM_FMTARGS\(\d\)", "", new_code)
    new_code = re.sub(r"IM_FMTLIST\(\d\)", "", new_code)
    # IM_VEC2_CLASS_EXTRA etc. have no final ";": srcML would swallow the following declarations
    new_code = re.sub(r"^(\s+IM_VEC[24]_CLASS_EXTRA)(\s)", r"\1;\2", new_code, flags=re.MULTILINE)
    new_code = re.sub(r"(?<!#define )\bIM_NODEBUGSTEP[ \t]+", "", new_code)
    new_code = new_code.replace("unsigned char", "uchar")
    return new_code


# Types which are not bound: functions using them are excluded
EXCLUDED_TYPES = [
    r"ImGuiContext",
    r"ImGuiIO",
    r"ImGuiPlatformIO",
    r"ImGuiStyle",
    r"ImDrawList",
    r"ImDrawData",
    r"ImDrawListSharedData",
    r"ImFont",
    r"ImFontAtlas",
    r"ImFontConfig",
    r"ImGuiStorage",
    r"ImGuiViewport",
    r"ImGuiWindowClass",
    r"ImGuiPayload",
    r"ImGuiTableSortSpecs",
    r"ImGuiMultiSelectIO",
    r"ImGuiSelectionBasicStorage",
    r"ImGuiSizeCallback",
    r"ImGuiInputTextCallbackData",
    r"ImGuiMemAllocFunc",
    r"ImGuiMemFreeFunc",
    r"ImGuiErrorLogCallback",
    r"ImGuiDockNode",
    r"ImTextureID",
    r"ImColor",
    r"va_list",
]


def make_options(for_stdlib: bool) -> LitgenOptions:
    options = LitgenOptions()  # pybind11 is litgen's default backend, as in SofaPython3

    # ---------------------------------------------------------------- General
    options.cpp_indent_size = 4
    options.namespaces_root = ["ImGui"]
    options.comments_python_names_in_backticks = True
    options.comments_python_modules = {"ImGui": "imgui"}
    options.python_max_line_length = -1
    options.python_convert_to_snake_case = True
    options.original_location_flag_show = False
    options.original_signature_flag_show = True
    options.python_run_black_formatter = False

    options.srcmlcpp_options.functions_api_prefixes = "IMGUI_API"
    options.fn_exclude_non_api = False
    options.srcmlcpp_options.header_filter_acceptable__regex = code_utils.append_regex(
        options.srcmlcpp_options.header_filter_acceptable__regex, "^IMGUI_DISABLE$|^IMGUI_HAS_DOCK$"
    )
    options.srcmlcpp_options.code_preprocess_function = preprocess_imgui_code
    options.srcmlcpp_options.flag_show_progress = False
    options.srcmlcpp_options.flag_quiet = True
    options.srcmlcpp_options.ignored_warnings = [
        WarningType.LitgenClassMemberSkipBitfield,
        WarningType.LitgenClassMemberUnparsableSize,
        WarningType.LitgenClassMemberNonNumericCStyleArray,
    ]

    # ---------------------------------------------------------------- Naming
    options.type_replacements = cpp_to_python.standard_type_replacements()
    options.type_replacements.merge_replacements(
        RegexReplacementList.from_string(
            r"""
            ^signed char$ -> int
            ^char$ -> int
            """
        )
    )
    options.function_names_replacements.merge_replacements(
        RegexReplacementList.from_string(
            r"""
            RGBtoHSV -> RgbToHsv
            HSVtoRGB -> HsvToRgb
            """
        )
    )
    options.type_replacements.add_last_replacement(r"ImGui([A-Z][a-zA-Z0-9]*)", r"\1")
    options.var_names_replacements.add_last_replacement(r"^id$", "id_")
    options.var_names_replacements.add_last_replacement(r"im_gui_selectable_flags_", "")
    options.var_names_replacements.add_last_replacement(r"im_gui_dock_node_flags_", "")
    options.var_names_replacements.add_last_replacement(r"im_gui_", "")

    options.enum_flag_remove_values_prefix = True
    options.enum_flag_remove_values_prefix_group_private = True
    options.enum_make_arithmetic__regex = r".*"
    options.enum_make_flag__regex = r".*"

    # ---------------------------------------------------------------- Exclusions
    # Only ImVec2 and ImVec4 are bound among the classes and structs
    options.class_exclude_by_name__regex = r"^(?!ImVec2$|ImVec4$).*"
    options.member_exclude_by_name_and_class__regex = {"ImVec2": r"^operator\[\]$", "ImVec4": r"^operator\[\]$"}

    excluded_types = join_regex(EXCLUDED_TYPES)
    options.fn_exclude_by_param_type__regex = join_regex(
        [
            r"^char$",
            r"^const ImWchar \*$",
            r"^const void \*$",  # pointer ids: use the str or int versions
            r"\* \*",
            rf"\b({excluded_types})\b",
        ]
    )
    options.fn_exclude_by_name__regex = join_regex(
        [
            # Context and frame management belong to SofaImGui
            r"^CreateContext$",
            r"^DestroyContext$",
            r"^GetCurrentContext$",
            r"^SetCurrentContext$",
            r"^NewFrame$",
            r"^EndFrame$",
            r"^Render$",
            r"^GetDrawData$",
            r"^UpdatePlatformWindows$",
            r"^RenderPlatformWindowsDefault$",
            r"^DestroyPlatformWindows$",
            r"^DockSpaceOverViewport$",
            r"^ShowDemoWindow$",  # imgui_demo is compiled, but the demo is for C++ developers
            # Functions returning a struct which is not bound
            r"^GetIO$",
            r"^GetPlatformIO$",
            r"^GetStyle$",
            r"^GetFont$",
            r"^GetWindowDrawList$",
            r"^GetForegroundDrawList$",
            r"^GetBackgroundDrawList$",
            r"^GetMainViewport$",
            r"^GetWindowViewport$",
            r"^FindViewportByID$",
            r"^FindViewportByPlatformHandle$",
            r"^GetStateStorage$",
            r"^GetDragDropPayload$",
            r"^AcceptDragDropPayload$",
            r"^SetDragDropPayload$",
            r"^TableGetSortSpecs$",
            r"^BeginMultiSelect$",
            r"^EndMultiSelect$",
            r"^GetDrawListSharedData$",
            # Memory, allocators, ini files, debug tools
            r"^MemAlloc$",
            r"^MemFree$",
            r"^SetAllocatorFunctions$",
            r"^GetAllocatorFunctions$",
            r"^LoadIniSettingsFromMemory$",
            r"^SaveIniSettingsToMemory$",
            r"^LoadIniSettingsFromDisk$",
            r"^SaveIniSettingsToDisk$",
            r"^DebugCheckVersionAndDataLayout$",
            r"^DebugLog",
            r"^GetKeyChordName$",
            # Pointer arithmetic or C function pointers
            r"^ColorConvertRGBtoHSV$",
            r"^ColorConvertHSVtoRGB$",
            r"^Combo$",  # replaced by the custom binding below (list of items)
            r"^ListBox$",  # replaced by the custom binding below (list of items)
            r"^SetNextWindowSizeConstraints$",
            r"^GetVersion$",
            # Raw void* buffers: use the typed versions (drag_float, slider_int...)
            r"Scalar$",
            r"ScalarN$",
        ]
        # InputText comes from imgui_stdlib.h (std::string version)
        + ([] if for_stdlib else [r"^InputText"])
    )
    options.fn_exclude_by_name_and_signature = {
        "Selectable": "const char *, bool, ImGuiSelectableFlags, const ImVec2 &",
        "MenuItem": "const char *, const char *, bool, bool",
        "PushID": "const char *, const char *",
        "GetID": "const char *, const char *",
    }

    # ---------------------------------------------------------------- Adaptations
    def is_immutable_cpp_type(cpp_type: str) -> bool:
        if cpp_type in ["ImGuiDataType_", "ImGuiKey", "ImGuiID", "ImS8", "ImU8", "ImS16", "ImU16",
                        "ImS32", "ImU32", "ImS64", "ImU64"]:
            return True
        return cpp_type.endswith("Flags")

    options.fn_params_adapt_mutable_param_with_default_value__fn_is_known_immutable_type = is_immutable_cpp_type
    options.class_copy__regex = r"^ImVec2$|^ImVec4$"

    options.fn_force_overload__regex = join_regex(
        [r"^SetScroll", r"^Drag", r"^Slider", r"^InputText", r"Popup", r"^Table", r"^SetWindowPos",
         r"^SetWindowSize", r"^SetWindowCollapsed", r"^IsKey", r"^IsMouse", r"^ColorPicker", r"^ColorEdit",
         r"^Shortcut", r"^SetItemKeyOwner"]
    )
    options.fn_return_force_policy_reference_for_pointers__regex = r".*"
    options.fn_return_force_policy_reference_for_references__regex = r".*"

    options.fn_params_replace_buffer_by_array__regex = r"^Plot"
    # Optional params removed from the Python signature (they keep their default value in C++)
    options.fn_params_exclude_types__regex = r"size_t[ ]*\*|^ImGuiInputTextCallback$|^void \*$"

    # bool* p_open, float* v, ... are returned: changed, v = imgui.slider_float("x", v, 0., 1.)
    options.fn_params_output_modifiable_immutable_to_return__regex = r".*"
    options.fn_params_replace_c_array_modifiable_by_boxed__regex = ""
    options.fn_params_text_end_names__regex = r"_end$"

    options.fn_params_type_replacements.add_replacements([(r"\bImVec2\b", "ImVec2Like"), (r"\bImVec4\b", "ImVec4Like")])

    return options


# Handwritten bindings appended to the generated module, for functions which litgen cannot adapt
CUSTOM_PYDEF = r"""
    ////////////////////    <custom bindings (generate_imgui.py)>    ////////////////////
    m.def("combo",
        [](const char* label, int current_item, const std::vector<std::string>& items, int popup_max_height_in_items) {
            std::vector<const char*> items_c;
            items_c.reserve(items.size());
            for (const auto& item : items)
                items_c.push_back(item.c_str());
            const bool changed = ImGui::Combo(label, &current_item, items_c.data(), static_cast<int>(items_c.size()), popup_max_height_in_items);
            return std::make_tuple(changed, current_item);
        },
        py::arg("label"), py::arg("current_item"), py::arg("items"), py::arg("popup_max_height_in_items") = -1,
        "Returns (changed, current_item)");
    m.def("list_box",
        [](const char* label, int current_item, const std::vector<std::string>& items, int height_in_items) {
            std::vector<const char*> items_c;
            items_c.reserve(items.size());
            for (const auto& item : items)
                items_c.push_back(item.c_str());
            const bool changed = ImGui::ListBox(label, &current_item, items_c.data(), static_cast<int>(items_c.size()), height_in_items);
            return std::make_tuple(changed, current_item);
        },
        py::arg("label"), py::arg("current_item"), py::arg("items"), py::arg("height_in_items") = -1,
        "Returns (changed, current_item)");
    module.def("color_convert_rgb_to_hsv",
        [](float r, float g, float b) {
            float h, s, v;
            ImGui::ColorConvertRGBtoHSV(r, g, b, h, s, v);
            return std::make_tuple(h, s, v);
        },
        py::arg("r"), py::arg("g"), py::arg("b"));
    module.def("color_convert_hsv_to_rgb",
        [](float h, float s, float v) {
            float r, g, b;
            ImGui::ColorConvertHSVtoRGB(h, s, v, r, g, b);
            return std::make_tuple(r, g, b);
        },
        py::arg("h"), py::arg("s"), py::arg("v"));

    // ImVec2 and ImVec4 can be given as tuples or lists, and unpacked: x, y = imgui.get_window_size()
    pyClassImVec2
        .def(py::init([](const py::sequence& s) {
            if (py::len(s) != 2)
                throw py::value_error("ImVec2 expects a sequence of 2 numbers");
            return ImVec2(s[0].cast<float>(), s[1].cast<float>());
        }), py::arg("xy"))
        .def("__iter__", [](const ImVec2& v) { return py::iter(py::make_tuple(v.x, v.y)); })
        .def("__len__", [](const ImVec2&) { return 2; })
        .def("__repr__", [](const ImVec2& v) { return "ImVec2(" + std::to_string(v.x) + ", " + std::to_string(v.y) + ")"; });
    pyClassImVec4
        .def(py::init([](const py::sequence& s) {
            if (py::len(s) != 4)
                throw py::value_error("ImVec4 expects a sequence of 4 numbers");
            return ImVec4(s[0].cast<float>(), s[1].cast<float>(), s[2].cast<float>(), s[3].cast<float>());
        }), py::arg("xyzw"))
        .def("__iter__", [](const ImVec4& v) { return py::iter(py::make_tuple(v.x, v.y, v.z, v.w)); })
        .def("__len__", [](const ImVec4&) { return 4; })
        .def("__repr__", [](const ImVec4& v) {
            return "ImVec4(" + std::to_string(v.x) + ", " + std::to_string(v.y) + ", " + std::to_string(v.z) + ", " + std::to_string(v.w) + ")";
        });
    py::implicitly_convertible<py::tuple, ImVec2>();
    py::implicitly_convertible<py::list, ImVec2>();
    py::implicitly_convertible<py::tuple, ImVec4>();
    py::implicitly_convertible<py::list, ImVec4>();

    // Functions which do not need a frame: defined on the module itself, without ImGuiFrameGuard
    module.def("get_version", []() { return std::string(IMGUI_VERSION); });
    module.def("is_drawing", []() { return isDrawingPythonGUI(); },
        "True inside the doDraw method of a Python additional GUI: the only place where ImGui functions can be called");
    ////////////////////    </custom bindings (generate_imgui.py)>    ////////////////////
"""

CUSTOM_PYI = '''
# <custom bindings (generate_imgui.py)>
def combo(label: str, current_item: int, items: List[str], popup_max_height_in_items: int = -1) -> Tuple[bool, int]:
    """Returns (changed, current_item)"""
    pass

def list_box(label: str, current_item: int, items: List[str], height_in_items: int = -1) -> Tuple[bool, int]:
    """Returns (changed, current_item)"""
    pass

def color_convert_rgb_to_hsv(r: float, g: float, b: float) -> Tuple[float, float, float]:
    pass

def color_convert_hsv_to_rgb(h: float, s: float, v: float) -> Tuple[float, float, float]:
    pass

def get_version() -> str:
    pass

def is_drawing() -> bool:
    """True inside the doDraw method of a Python additional GUI: the only place where ImGui functions can be called"""
    pass
# </custom bindings (generate_imgui.py)>
'''

CPP_HEADER = """/******************************************************************************
*                 SOFA, Simulation Open-Framework Architecture                *
*                    (c) 2006 INRIA, USTL, UJF, CNRS, MGH                     *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU General Public License as published by the Free  *
* Software Foundation; either version 2 of the License, or (at your option)   *
* any later version.                                                          *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for    *
* more details.                                                               *
*                                                                             *
* You should have received a copy of the GNU General Public License along     *
* with this program. If not, see <http://www.gnu.org/licenses/>.              *
*******************************************************************************
* Authors: The SOFA Team and external contributors (see Authors.txt)          *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
// ---------------------------------------------------------------------------
// AUTOGENERATED by bindings/generator/generate_imgui.py from imgui {version}:
// do not edit by hand, edit the generator and run it again.
// ---------------------------------------------------------------------------
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/functional.h>

#include <imgui.h>
#include <imgui_internal.h>
#include <misc/cpp/imgui_stdlib.h>

#include <tuple>
#include <string>
#include <vector>

#include "../ImGuiFrameGuard.h"

namespace py = pybind11;

using uint = unsigned int;
using uchar = unsigned char;

namespace sofaimgui::python3
{

namespace
{
/// Wraps the module so that every function defined with m.def() checks that it is called while ImGui can draw
struct GuardedModule
{
    py::module_& module;

    template <typename Func, typename... Extra>
    GuardedModule& def(const char* name, Func&& f, const Extra&... extra)
    {
        module.def(name, std::forward<Func>(f), extra..., py::call_guard<ImGuiFrameGuard>());
        return *this;
    }

    operator py::handle() const { return module; }
};
} // namespace

void moduleAddImGui(py::module_& module)
{{
    GuardedModule m{module};

"""

CPP_FOOTER = """
}

} // namespace sofaimgui::python3
"""


def check_imgui_version(imgui_dir: str) -> str:
    with open(os.path.join(imgui_dir, "imgui.h"), encoding="utf-8") as f:
        match = re.search(r'#define IMGUI_VERSION\s+"([^"]+)"', f.read())
    if match is None:
        sys.exit(f"Could not find IMGUI_VERSION in {imgui_dir}/imgui.h")
    version = match.group(1)
    if version != EXPECTED_IMGUI_VERSION:
        print(f"Warning: imgui {version} found, the generator was written for {EXPECTED_IMGUI_VERSION}: "
              "check the generated bindings carefully.")
    return version


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("imgui_dir", help="imgui source directory (imgui_SOURCE_DIR in CMakeCache.txt)")
    args = parser.parse_args()
    imgui_dir = os.path.abspath(args.imgui_dir)
    version = check_imgui_version(imgui_dir)

    generator = litgen.LitgenGenerator(make_options(for_stdlib=False))
    print("Processing imgui.h")
    generator.process_cpp_file(os.path.join(imgui_dir, "imgui.h"))
    generator.lg_context.options = make_options(for_stdlib=True)
    print("Processing misc/cpp/imgui_stdlib.h")
    generator.process_cpp_file(os.path.join(imgui_dir, "misc", "cpp", "imgui_stdlib.h"))

    pydef_code = generator.pydef_code()
    stub_code = generator.stub_code()

    os.makedirs(os.path.dirname(OUTPUT_CPP), exist_ok=True)
    with open(OUTPUT_CPP, "w", encoding="utf-8", newline="\n") as f:
        f.write(CPP_HEADER.replace("{version}", version).replace("{{", "{"))
        f.write(pydef_code)
        f.write(CUSTOM_PYDEF)
        f.write(CPP_FOOTER)

    with open(OUTPUT_PYI, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"# AUTOGENERATED by bindings/generator/generate_imgui.py from imgui {version}: do not edit by hand.\n")
        f.write("# Stubs of SofaImGui.imgui\n")
        f.write("import sys\nfrom typing import List, Tuple, Optional, overload\nimport numpy as np\n")
        f.write("import enum\n\n")
        f.write("ImVec2Like = ImVec2 | Tuple[float, float] | List[float]\n")
        f.write("ImVec4Like = ImVec4 | Tuple[float, float, float, float] | List[float]\n")
        f.write("ID = int\nKeyChord = int\nImU32 = int\nImU64 = int\nImWchar = int\n")
        # Flags and enums are passed as int: e.g. WindowFlags = int  # see WindowFlags_
        for enum_name in re.findall(r"^class (\w+)_\(enum\.", stub_code, flags=re.MULTILINE):
            f.write(f"{enum_name} = int  # see {enum_name}_\n")
        f.write("\n")
        f.write(stub_code)
        f.write(CUSTOM_PYI)

    print(f"Written {OUTPUT_CPP}")
    print(f"Written {OUTPUT_PYI}")


if __name__ == "__main__":
    main()
