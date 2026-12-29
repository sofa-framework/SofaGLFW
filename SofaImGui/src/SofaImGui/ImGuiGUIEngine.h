/******************************************************************************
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
#pragma once
#include <SofaImGui/config.h>

#include <memory>
#include <SofaGLFW/BaseGUIEngine.h>
#include <sofa/gl/FrameBufferObject.h>

#include "guis/AdditionalGUIRegistry.h"
#include "windows/WindowState.h"
#include <sofa/gui/common/FilesRecentlyOpenedManager.h>

using windows::WindowState;

struct GLFWwindow;
struct GLFWmonitor;

namespace sofa::glfw
{
    class SofaGLFWBaseGUI;
}

namespace sofaimgui
{

class ImGuiGUIEngine : public sofaglfw::BaseGUIEngine
{
public:

    ImGuiGUIEngine() ;
    ~ImGuiGUIEngine();

    void init() override;
    void initBackend(GLFWwindow*) override;
    void startFrame(sofaglfw::SofaGLFWBaseGUI*) override;
    void endFrame() override;
    void beforeDraw(GLFWwindow* window) override;
    void afterDraw() override;
    void terminate() override;
    bool isTerminated() const override { return m_isTerminated; };
    bool dispatchMouseEvents() override;
    bool dispatchKeyboardEvents() override;
    void contentScaleChanged(float xscale, float yscale) override;
    void setSimulation(sofa::core::sptr<sofa::simulation::Node>& groot, const std::string& filename = std::string("")) override;

    // apply global scale on the given monitor (if null, it will fetch the main monitor)
    void setScale(float globalScale);

    // reset counters
    void resetCounter() override;
    
    sofa::type::Vec2i getFrameBufferPixels(std::vector<uint8_t>& pixels) override;

    // open file
    void openFile(sofaglfw::SofaGLFWBaseGUI* baseGUI, sofa::core::sptr<sofa::simulation::Node>& groot) override;

    // load file
    void loadFile(sofaglfw::SofaGLFWBaseGUI* baseGUI, sofa::core::sptr<sofa::simulation::Node>& groot, std::string filePathName, bool reload = false) override;
    
    // save screenshot
    void saveNamedScreenshot(sofaglfw::SofaGLFWBaseGUI* baseGUI, std::string filename = std::string(""), int compression_level = -1) override;
    void saveScreenshot(sofaglfw::SofaGLFWBaseGUI* baseGUI);

protected:
    std::unique_ptr<sofa::gl::FrameBufferObject> m_fbo;
    std::pair<unsigned int, unsigned int> m_currentFBOSize;
    std::pair<float, float> m_viewportWindowSize;
    bool isMouseOnViewport { false };

    struct Settings;
    std::unique_ptr<Settings> settings;

    using _ImGuiID = unsigned int;
    void resetView(_ImGuiID dockspace_id, const char *windowNameSceneGraph, const char *winNameSelectionDescription, const char *windowNameLog, const char *windowNameViewport) ;
    GLFWmonitor* findMyMonitor(GLFWwindow* glfwWindow);
    void loadFont(float yscale);

    // WindowState members
    windows::WindowState winManagerProfiler;
    windows::WindowState winManagerSceneGraph;
    windows::WindowState winManagerSelectionDescription;
    windows::WindowState winManagerPerformances;
    windows::WindowState winManagerDisplayFlags;
    windows::WindowState winManagerPlugins;
    windows::WindowState winManagerComponents;
    windows::WindowState winManagerLog;
    windows::WindowState winManagerMouse;
    windows::WindowState winManagerSnapshot;
    windows::WindowState winManagerSettings;
    windows::WindowState winManagerViewPort;
    windows::WindowState winManagerMappingGraph;
    std::map<std::string, windows::WindowState> winManagerAdditionalGUIs;
    windows::WindowState firstRunState;

    bool isViewportDisplayedForTheFirstTime{true};
    sofa::type::Vec2f lastViewPortPos;
    bool m_imguiNeedViewReset;
    std::string m_localeBackup;
    unsigned long m_screenshotCounter{0};
    bool m_isTerminated{ false };
    std::size_t m_frameCount{0};
    static inline constexpr int s_NB_PBOS = 2;
    GLuint m_pbos[s_NB_PBOS];
    sofa::type::Vec2i m_pboSize;

    sofa::gui::common::FilesRecentlyOpenedManager m_recentFilesManager;
};

} // namespace sofaimgui
