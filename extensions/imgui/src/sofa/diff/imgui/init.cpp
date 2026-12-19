/******************************************************************************
*                                 SOFA.Diff                                   *
*                              (c) 2026 INRIA                                 *
*                                                                             *
* This program is free software; you can redistribute it and/or modify it     *
* under the terms of the GNU Lesser General Public License as published by    *
* the Free Software Foundation; either version 2.1 of the License, or (at     *
* your option) any later version.                                             *
*                                                                             *
* This program is distributed in the hope that it will be useful, but WITHOUT *
* ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or       *
* FITNESS FOR A PARTICULAR PURPOSE. See the GNU Lesser General Public License *
* for more details.                                                           *
*                                                                             *
* You should have received a copy of the GNU Lesser General Public License    *
* along with this program. If not, see <http://www.gnu.org/licenses/>.        *
*******************************************************************************
* Authors: Léo Bois, Paul Baksic                                              *
*                                                                             *
* Contact information: contact@sofa-framework.org                             *
******************************************************************************/
#include <sofa/diff/imgui/init.h>

#include <sofa/helper/system/PluginManager.h>

namespace sofadiff
{
extern void registerLoopsControlsGUI();
}

namespace sofadiff::imgui
{

extern "C" {
    SOFA_SOFADIFF_IMGUI_API void initExternalModule();
    SOFA_SOFADIFF_IMGUI_API const char* getModuleName();
    SOFA_SOFADIFF_IMGUI_API const char* getModuleVersion();
    SOFA_SOFADIFF_IMGUI_API const char* getModuleLicense();
    SOFA_SOFADIFF_IMGUI_API const char* getModuleDescription();
}

void initExternalModule()
{
    init();
}

void init()
{
    static bool first = true;
    if (first)
    {
        first = false;

        // make sure that this plugin is registered into the PluginManager
        sofa::helper::system::PluginManager::getInstance().registerPlugin(MODULE_NAME);

        registerLoopsControlsGUI();
    }
}

const char* getModuleName()
{
    return MODULE_NAME;
}

const char* getModuleVersion()
{
    return MODULE_VERSION;
}

const char* getModuleLicense()
{
    return "LGPL";
}

const char* getModuleDescription()
{
    return "ImGui windows for SOFA.Diff.";
}

}
