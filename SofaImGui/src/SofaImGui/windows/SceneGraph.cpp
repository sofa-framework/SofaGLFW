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

#include <SofaImGui/ImGuiGUIEngine.h>
#include <SofaGLFW/SofaGLFWBaseGUI.h>
#include <sofa/helper/logging/LoggingMessageHandler.h>
#include <sofa/core/loader/SceneLoader.h>
#include <sofa/simulation/SceneLoaderFactory.h>
#include <sofa/simulation/Simulation.h>
#include <imgui.h>
#include <IconsFontAwesome6.h>
#include <SofaImGui/ImGuiDataWidget.h>
#include <sofa/type/vector.h>
#include <sofa/simulation/Node.h>
#include <sofa/core/ObjectFactory.h>
#include <SofaImGui/ObjectColor.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/component/visual/LineAxis.h>
#include <sofa/gui/common/BaseGUI.h>
#include "SceneGraph.h"
#include <sofa/simulation/DeactivatedNodeVisitor.h>

namespace windows
{

    bool drawExpandableObject(sofa::core::objectmodel::Base * obj, bool isNodeHighlighted, const char* icon, const ImVec4 objectColor,  std::set<sofa::core::objectmodel::Base*>& componentToOpen, const std::set<sofa::core::objectmodel::Base*>& currentSelection, sofa::core::objectmodel::Base*  &clickedObject)
    {
        const auto& objName = obj->getName();
        auto* node = dynamic_cast<sofa::simulation::Node*>(obj);

        ImGui::PushStyleColor(ImGuiCol_Text, objectColor);

        //Tree expand drawing (tick + icon)
        ImGui::PushID(obj);
        const bool open = ImGui::TreeNode((std::string(icon) + std::string("  ")) .c_str());
        ImGui::PopID();

        //Name drawing to be able to select the node for inspection
        ImGui::PushID(&objName);
        ImGui::SameLine();
        auto XPos = ImGui::GetCursorPosX();
        //We don't write anything to just get the "clickable" space, the name is writent after we know if it is clicked or not
        ImGui::TreeNodeEx("",ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_Leaf);
        if (ImGui::IsItemClicked())
        {
            if (ImGui::IsMouseDoubleClicked(0))
            {
                componentToOpen.insert(obj);
                clickedObject = nullptr;
            }
            else
            {
                clickedObject = obj;
            }
        }

        if (ImGui::BeginPopupContextItem())
        {
            ImGui::Text("%s", obj->getPathName().c_str());
            if (node)
            {
                const auto isActivated = node->is_activated.getValue();
                if (ImGui::MenuItem(isActivated ? "Deactivate Node" : "Activate Node"))
                {
                    node->setActive(!isActivated);

                    sofa::simulation::DeactivationVisitor v(sofa::core::execparams::defaultInstance(), !isActivated);
                    node->executeVisitor(&v);
                }
            }
            ImGui::EndPopup();
        }

        ImGui::SameLine();
        //Now actually write the name
        bool doHighLight = isNodeHighlighted || ((clickedObject == obj) !=  currentSelection.contains(obj));
        if (doHighLight)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1,1,0,1));
        }

        if (node && !node->isActive())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1,0,0,1));
        }

        ImGui::SetCursorPosX(XPos);

        ImGui::Text("%s", obj->getName().c_str());

        // Pop in reverse push order: isActive was pushed last, so pop it first.
        if (node && !node->isActive())
        {
            ImGui::PopStyleColor();
        }
        if (doHighLight)
        {
            ImGui::PopStyleColor();
        }

        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", obj->getClassName().c_str());

        ImGui::PopStyleColor();

        ImGui::PopID();
        return open;
    }

    void objectContextMenu(sofa::core::objectmodel::Base* obj, const char* popupId)
    {
        if (ImGui::BeginPopupContextItem(popupId))
        {
            ImGui::Text("%s", obj->getPathName().c_str());

            sofa::core::ObjectFactory::ClassEntry entry =
                sofa::core::ObjectFactory::getInstance()->getEntry(obj->getClassName());
            if (!entry.creatorMap.empty())
            {
                if (!entry.documentationURL.empty() &&
                    entry.documentationURL != std::string("TODO"))
                {
                    ImGui::TextLinkOpenURL("Go to documentation", entry.documentationURL.c_str());
                }
            }
            ImGui::EndPopup();
        }
    }

    bool drawNonExpandableObject(sofa::core::objectmodel::Base * obj, bool isObjectHighlighted, const char* icon, const ImVec4 objectColor,  std::set<sofa::core::objectmodel::Base*>& componentToOpen, const std::set<sofa::core::objectmodel::Base*>& currentSelection, sofa::core::objectmodel::Base*  &clickedObject)
    {
        ImGui::PushID(obj);

        ImGuiTreeNodeFlags objectFlags = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_NoTreePushOnOpen | ImGuiTreeNodeFlags_Leaf;;

        const auto& objectName = obj->getName();
        const auto objectClassName = obj->getClassName();

        ImGui::PushStyleColor(ImGuiCol_Text, objectColor);

        const auto objectOpen = ImGui::TreeNodeEx(icon, objectFlags);
        ImGui::PopStyleColor();

        if (ImGui::IsItemClicked())
        {
            if (ImGui::IsMouseDoubleClicked(0))
            {
                componentToOpen.insert(obj);
                clickedObject = nullptr;
            }
            else
            {
                clickedObject = obj;
            }
        }

        objectContextMenu(obj, (obj->getPathName() + "_instance").c_str());

        ImGui::SameLine();

        bool doHighLight = isObjectHighlighted || ((clickedObject == obj) !=  currentSelection.contains(obj));
        if (doHighLight)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1,1,0,1));
        }
        ImGui::Text("%s", objectName.c_str());
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", objectClassName.c_str());
        objectContextMenu(obj, (obj->getPathName() + "_class").c_str());
        ImGui::PopID();

        if (doHighLight)
        {
            ImGui::PopStyleColor();
        }

        return objectOpen;
    }

    void drawDatasAsExpandable(std::vector<sofa::core::BaseData*> & datas,
                               std::set<sofa::core::objectmodel::Base*>& focusedComponents)
    {
        for (auto& data : datas)
        {
            const bool isOpen = ImGui::CollapsingHeader(data->m_name.c_str());
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::TextDisabled("%s", data->getHelp().c_str());
                ImGui::TextDisabled("Type: %s", data->getValueTypeString().c_str());
                ImGui::EndTooltip();
            }
            if (isOpen)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyle().Colors[ImGuiCol_TextDisabled]);
                ImGui::TextWrapped("%s", data->getHelp().c_str());

                if (data->getParent())
                {
                    const auto linkPath = data->getParent()->getLinkPath();
                    if (!linkPath.empty())
                    {
                        ImGui::TextWrapped("%s", linkPath.c_str());
                        if (ImGui::IsItemHovered())
                        {
                            ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                        }
                        if (ImGui::IsItemClicked())
                        {
                            auto* owner = dynamic_cast<sofa::core::objectmodel::BaseObject*>(data->getParent()->getOwner());
                            if (owner)
                                focusedComponents.insert(owner);
                        }
                    }
                }

                ImGui::PopStyleColor();
                sofaimgui::showWidget(*data);
            }
        }
    }

    void drawObjectLinks(sofa::core::objectmodel::Base* component)
    {
        for (const auto* link : component->getLinks())
        {
            const auto linkValue = link->getValueString();
            const auto linkTitle = link->getName();

            const bool isOpenData = ImGui::CollapsingHeader(linkTitle.c_str());
            if (ImGui::IsItemHovered())
            {
                ImGui::BeginTooltip();
                ImGui::TextDisabled("%s", link->getHelp().c_str());
                ImGui::EndTooltip();
            }
            if (isOpenData)
            {
                ImGui::TextDisabled("%s", link->getHelp().c_str());
                ImGui::TextWrapped("%s", linkValue.c_str());
            }
        }
    }

    void drawObjectInfos(sofa::core::objectmodel::Base* component)
    {
        ImGui::Text("Name: %s", component->getClassName().c_str());
        ImGui::Spacing();
        ImGui::TextDisabled("Template:");
        ImGui::TextWrapped("%s", component->getClass()->templateName.c_str());
        ImGui::Spacing();
        ImGui::TextDisabled("Namespace:");
        ImGui::TextWrapped("%s", component->getClass()->namespaceName.c_str());

        sofa::core::ObjectFactory::ClassEntry entry = sofa::core::ObjectFactory::getInstance()->getEntry(component->getClassName());
        if (! entry.creatorMap.empty())
        {
            ImGui::Spacing();
            ImGui::TextDisabled("Description:");
            ImGui::TextWrapped("%s", entry.description.c_str());
        }

        const std::string instantiationSourceFilename = component->getInstanciationSourceFileName();
        if (!instantiationSourceFilename.empty())
        {
            ImGui::Spacing();
            ImGui::TextDisabled("Definition:");
            ImGui::TextWrapped("%s", component->getInstanciationSourceFileName().c_str());
        }

    }

    void drawObjectLogs(sofa::core::objectmodel::Base* component)
    {
        const auto& messages = component->getLoggedMessages();
        if (ImGui::BeginTable(std::string("logTableComponent"+component->getName()).c_str(), 2, ImGuiTableFlags_RowBg))
        {
            ImGui::TableSetupColumn("message type", ImGuiTableColumnFlags_WidthFixed);
            ImGui::TableSetupColumn("message", ImGuiTableColumnFlags_WidthStretch);
            for (const auto& message : messages)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();

                constexpr auto writeMessageType = [](const sofa::helper::logging::Message::Type t)
                {
                    switch (t)
                    {
                        case sofa::helper::logging::Message::Advice     : return ImGui::TextColored(ImVec4(0.f, 0.5686f, 0.9176f, 1.f), "[SUGGESTION]");
                        case sofa::helper::logging::Message::Deprecated : return ImGui::TextColored(ImVec4(0.5529f, 0.4314f, 0.3882f, 1.f), "[DEPRECATED]");
                        case sofa::helper::logging::Message::Warning    : return ImGui::TextColored(ImVec4(1.f, 0.4275f, 0.f, 1.f), "[WARNING]");
                        case sofa::helper::logging::Message::Info       : return ImGui::Text("[INFO]");
                        case sofa::helper::logging::Message::Error      : return ImGui::TextColored(ImVec4(0.8667f, 0.1725f, 0.f, 1.f), "[ERROR]");
                        case sofa::helper::logging::Message::Fatal      : return ImGui::TextColored(ImVec4(0.8353, 0.f, 0.f, 1.f), "[FATAL]");
                        case sofa::helper::logging::Message::TEmpty     : return ImGui::Text("[EMPTY]");
                        default: return;
                    }
                };
                writeMessageType(message.type());

                ImGui::TableNextColumn();
                ImGui::TextWrapped("%s", message.message().str().c_str());
            }
            ImGui::EndTable();
        }
    }

    namespace
    {
        using ComponentSet = std::set<sofa::core::objectmodel::Base*>;

        void findAttachedComponents(sofa::core::objectmodel::BaseObject* object, const ComponentSet& candidates, ComponentSet& attached)
        {
            if (candidates.contains(object))
                attached.insert(object);
            for (const auto& slave : object->getSlaves())
                findAttachedComponents(slave.get(), candidates, attached);
        }

        /// Insert in @p attached the candidates found in the graph under @p node.
        /// The candidates may have been deleted, so they are only compared by address. Even a cast from
        /// BaseObject* to Base* is not allowed: it reads the object, because Base is a virtual base class.
        void findAttachedComponents(sofa::simulation::Node* node, const ComponentSet& candidates, ComponentSet& attached)
        {
            if (candidates.contains(node))
                attached.insert(node);
            for (const auto& object : node->object)
                findAttachedComponents(object.get(), candidates, attached);
            for (const auto& child : node->child)
                findAttachedComponents(child.get(), candidates, attached);
        }
    }

    void showSceneGraph(sofa::core::sptr<sofa::simulation::Node> groot,
                        const char* const& windowNameSceneGraph,
                        std::set<sofa::core::objectmodel::Base*>& openedComponents,
                        std::set<sofa::core::objectmodel::Base*>& focusedComponents,
                        std::set<sofa::core::objectmodel::Base*>& currentSelection,
                        WindowState& winManagerSceneGraph, WindowState& winManagerSelectionDescription)
    {
        std::set<sofa::core::objectmodel::Base*> componentToOpen;

        // Clear all raw pointer sets when the scene root changes (e.g. reload)
        // to avoid dereferencing dangling pointers from the previous scene.
        static std::map<sofa::core::objectmodel::Base*, int> resizeWindow;
        static sofa::simulation::Node* s_lastGroot = nullptr;
        if (s_lastGroot != groot.get())
        {
            openedComponents.clear();
            focusedComponents.clear();
            currentSelection.clear();
            resizeWindow.clear();
            winManagerSelectionDescription.setState(false);
            s_lastGroot = groot.get();
        }

        // Components can also be deleted while the root remains the same (e.g. simulation closed,
        // or component removed by a script).
        ComponentSet candidates = openedComponents;
        candidates.insert(focusedComponents.begin(), focusedComponents.end());
        candidates.insert(currentSelection.begin(), currentSelection.end());
        if (!candidates.empty())
        {
            ComponentSet attached;
            findAttachedComponents(groot.get(), candidates, attached);

            const auto isDetached = [&attached](auto* component) { return !attached.contains(component); };
            std::erase_if(openedComponents, isDetached);
            std::erase_if(focusedComponents, isDetached);
            std::erase_if(currentSelection, isDetached);
            std::erase_if(resizeWindow, [&isDetached](const auto& entry) { return isDetached(entry.first); });
        }

        if (*winManagerSceneGraph.getStatePtr())
        {
            if (ImGui::Begin(windowNameSceneGraph, winManagerSceneGraph.getStatePtr()))
            {
                const bool expand = ImGui::Button(ICON_FA_EXPAND);
                ImGui::SameLine();
                const bool collapse = ImGui::Button(ICON_FA_COMPRESS);
                ImGui::SameLine();
                static bool showSearch = false;
                if (ImGui::Button(ICON_FA_MAGNIFYING_GLASS))
                {
                    showSearch = !showSearch;
                }

                static ImGuiTextFilter filter;
                if (showSearch)
                {
                    filter.Draw("Search");
                }

                unsigned int treeDepth {};
                sofa::core::objectmodel::Base* clickedObject = nullptr ;

                std::function<void(sofa::simulation::Node*)> showNode;
                showNode = [&showNode, &treeDepth, expand, collapse,
                            &componentToOpen, &currentSelection, &clickedObject](sofa::simulation::Node* node)
                {
                    if (node == nullptr) return;
                    if (treeDepth == 0)
                        ImGui::SetNextItemOpen(true, ImGuiCond_Once);
                    if (expand)
                        ImGui::SetNextItemOpen(true);
                    if (collapse)
                        ImGui::SetNextItemOpen(false);
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();

                    ////Label and tree expand drawing
                    const bool isNodeHighlighted = !filter.Filters.empty() && filter.PassFilter(node->getName().c_str());
                    bool open = drawExpandableObject(node, isNodeHighlighted, ICON_FA_CUBES, ImVec4(1,1,1,1), componentToOpen, currentSelection, clickedObject);

                    if (open)
                    {
                        for (const auto object : node->getNodeObjects())
                        {
                            ImGui::TableNextRow();
                            ImGui::TableNextColumn();

                            ImVec4 objectColor;

                            auto icon = ICON_FA_CUBE;
                            if (object->countLoggedMessages({sofa::helper::logging::Message::Error, sofa::helper::logging::Message::Fatal})!=0)
                            {
                                icon = ICON_FA_BUG;
                                objectColor = ImVec4(1.f, 0.f, 0.f, 1.f); //red
                            }
                            else if (object->countLoggedMessages({sofa::helper::logging::Message::Warning})!=0)
                            {
                                icon = ICON_FA_TRIANGLE_EXCLAMATION;
                                objectColor = ImVec4(1.f, 0.5f, 0.f, 1.f); //orange
                            }
                            else if (object->countLoggedMessages({sofa::helper::logging::Message::Info, sofa::helper::logging::Message::Deprecated, sofa::helper::logging::Message::Advice})!=0)
                            {
                                objectColor = sofaimgui::getObjectColor(object);
                                icon = ICON_FA_COMMENT;
                            }
                            else
                            {
                                objectColor = sofaimgui::getObjectColor(object);
                            }

                            const auto& slaves = object->getSlaves();
                            if (!slaves.empty())
                            {
                                if (expand)
                                    ImGui::SetNextItemOpen(true);
                                if (collapse)
                                    ImGui::SetNextItemOpen(false);

                            }

                            const bool isObjectHighlighted = !filter.Filters.empty() && (filter.PassFilter(object->getName().c_str()) || filter.PassFilter(object->getClassName().c_str()));
                            bool objectOpen;
                            if (slaves.empty())
                                objectOpen = drawNonExpandableObject(object,isObjectHighlighted, icon, objectColor, componentToOpen, currentSelection, clickedObject );
                            else
                                objectOpen = drawExpandableObject(object,isObjectHighlighted, icon, objectColor, componentToOpen, currentSelection, clickedObject );


                            if (objectOpen && !slaves.empty())
                            {
                                for (const auto& slave : slaves)
                                {
                                    ImGui::TableNextRow();
                                    ImGui::TableNextColumn();

                                    const bool isSlaveHighlighted = !filter.Filters.empty() && (filter.PassFilter(slave->getName().c_str()) || filter.PassFilter(slave->getClassName().c_str()));
                                    drawNonExpandableObject(slave.get(), isSlaveHighlighted, ICON_FA_CUBE, ImVec4(1,1,1,1), componentToOpen, currentSelection, clickedObject );

                                }
                                ImGui::TreePop();
                            }
                        }
                        ++treeDepth;
                        for (const auto child : node->getChildren())
                        {
                            showNode(dynamic_cast<sofa::simulation::Node*>(child));
                        }

                        --treeDepth;
                        ImGui::TreePop();
                    }
                };

                static ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_BordersV | ImGuiTableFlags_BordersOuterH | ImGuiTableFlags_Resizable | ImGuiTableFlags_RowBg | ImGuiTableFlags_NoBordersInBody;

                if (ImGui::BeginTable("sceneGraphTable", 2, flags ))
                {
                    ImGui::TableSetupScrollFreeze(0, 1); // Make top row always visible
                    ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_NoHide);
                    ImGui::TableSetupColumn("Class Name", ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("A").x * 12.0f);
                    ImGui::TableHeadersRow();

                    showNode(groot.get());

                    ImGui::EndTable();
                }

                if (clickedObject && *winManagerSceneGraph.getStatePtr())
                {
                    if(!currentSelection.contains(clickedObject)){
                        currentSelection.clear();
                        currentSelection.insert(clickedObject);
                        winManagerSelectionDescription.setState(true);
                    }
                    else
                    {
                        currentSelection.erase(clickedObject);
                        winManagerSelectionDescription.setState(false);
                    }
                }

            }
            ImGui::End();

        }



        openedComponents.insert(componentToOpen.begin(), componentToOpen.end());
        openedComponents.insert(focusedComponents.begin(), focusedComponents.end());

        sofa::type::vector<sofa::core::objectmodel::Base*> toRemove;
        for (auto* component : openedComponents)
        {
            bool isOpen = true;
            ImGui::PushStyleColor(ImGuiCol_Text, sofaimgui::getObjectColor(component));
            const bool firstOpen = componentToOpen.contains(component);
            ImGuiWindowFlags componentWindowFlags = 0;
            if (firstOpen)
            {
                resizeWindow[component] = 3; //it takes 3 frames to auto-resize according to the contents (determined empirically)
            }

            if (resizeWindow[component] > 0) //auto-resize only when opening the window
            {
                componentWindowFlags |= ImGuiWindowFlags_AlwaysAutoResize;
                resizeWindow[component]--;
            }
            
            if (ImGui::Begin((ICON_FA_CUBE "  " + component->getName() + " (" + component->getPathName() + ")").c_str(), &isOpen, componentWindowFlags))
            {
                ImGui::PopStyleColor();
                std::map<std::string, std::vector<sofa::core::BaseData*> > groupMap;
                for (auto* data : component->getDataFields())
                {
                    groupMap[data->getGroup()].push_back(data);
                }
                if (ImGui::BeginTabBar(("##tabs"+component->getName()).c_str(), ImGuiTabBarFlags_FittingPolicyScroll | ImGuiTabBarFlags_NoCloseWithMiddleMouseButton))
                {
                    for (auto& [group, datas] : groupMap)
                    {
                        const auto groupName = group.empty() ? "Property" : group;
                        // ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
                        if (ImGui::BeginTabItem(groupName.c_str()))
                        {
                            drawDatasAsExpandable(datas, focusedComponents);
                            ImGui::EndTabItem();
                        }
                    }
                    // ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
                    if (ImGui::BeginTabItem("Links"))
                    {
                        drawObjectLinks(component);
                        ImGui::EndTabItem();
                    }
                    if (ImGui::BeginTabItem("Infos"))
                    {
                        drawObjectInfos(component);
                        ImGui::EndTabItem();
                    }
                    if (ImGui::BeginTabItem("Messages"))
                    {
                        drawObjectLogs(component);
                        ImGui::EndTabItem();
                    }

                    ImGui::EndTabBar();
                }
            }
            else
            {
                ImGui::PopStyleColor();
            }
            ImGui::End();
            if (!isOpen)
            {
                toRemove.push_back(component);
            }

        }
        while(!toRemove.empty())
        {
            auto it = openedComponents.find(toRemove.back());
            if (it != openedComponents.end())
            {
                openedComponents.erase(it);
            }
            resizeWindow.erase(toRemove.back());
            focusedComponents.erase(toRemove.back());
            toRemove.pop_back();
        }
    }

    void showSelection(sofa::core::sptr<sofa::simulation::Node> groot,
                        const char* const& windowNameSelectionDescription,
                        std::set<sofa::core::objectmodel::Base*>& currentSelection,
                        std::set<sofa::core::objectmodel::Base*>& focusedComponents,
                        WindowState& winSelectionDescription)
    {
        SOFA_UNUSED(groot);
        if (*winSelectionDescription.getStatePtr())
        {
            if (ImGui::Begin(windowNameSelectionDescription, winSelectionDescription.getStatePtr()))
            {
                if (currentSelection.size() > 0)
                {
                    sofa::core::objectmodel::Base* clickedObject = (*currentSelection.begin());
                    if (clickedObject != nullptr)
                    {
                        ImGui::TextWrapped("%s", (ICON_FA_CUBE "  " + clickedObject->getName()).c_str());

                        ImGui::Separator();
                        ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
                        std::map<std::string, std::vector<sofa::core::BaseData*> > groupMap;
                        for (auto* data : clickedObject->getDataFields())
                        {
                            groupMap[data->getGroup()].push_back(data);
                        }
                        for (auto& [group, datas] : groupMap)
                        {
                            const auto groupName = group.empty() ? "Property" : group;
                            ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
                            if (ImGui::CollapsingHeader(groupName.c_str()))
                            {
                                ImGui::Indent();
                                drawDatasAsExpandable(datas, focusedComponents);
                                ImGui::Unindent();
                            }
                        }
                        ImGui::SetNextItemOpen(true, ImGuiCond_Appearing);
                        if (ImGui::CollapsingHeader("Links"))
                        {
                            ImGui::Indent();
                            drawObjectLinks(clickedObject);
                            ImGui::Unindent();
                        }
                        if (ImGui::CollapsingHeader("Infos"))
                        {
                            ImGui::Indent();
                            drawObjectInfos(clickedObject);
                            ImGui::Unindent();
                        }
                        if (ImGui::CollapsingHeader("Messages"))
                        {
                            ImGui::Indent();
                            drawObjectLogs(clickedObject);
                            ImGui::Unindent();
                        }
                    }
                }
                else
                {
                    ImGui::TextWrapped("Please select an object to show its details here");
                }
            }
            ImGui::End();
        }
        else
        {
            currentSelection.clear();
            focusedComponents.clear();
        }


    }


}
