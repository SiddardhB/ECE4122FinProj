#include "GUIManager.h"
#include <imgui.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <cmath>

bool GUIManager::initialize(GLFWwindow* window)
{
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui::GetStyle().WindowRounding = 6.0f;
    ImGui::GetIO().IniFilename = nullptr;
    if (!ImGui_ImplGlfw_InitForOpenGL(window, true))
    {
        ImGui::DestroyContext();
        return false;
    }
    if (!ImGui_ImplOpenGL3_Init("#version 330 core"))
    {
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        return false;
    }
    return true;
}

void GUIManager::shutdown()
{
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}

void GUIManager::beginFrame()
{
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
}

GUIActions GUIManager::draw(SimulationControls& c, Camera2D& camera,
                            const std::vector<Shapes>& objects,
                            const PhysicsToolbox& physics, const FrameStats& stats)
{
    GUIActions actions;
    ImGui::SetNextWindowPos(ImVec2(12, 12), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(315, 0), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Physics Sandbox | ECE 4122"))
    {
        ImGui::TextDisabled("SIMULATION");
        if (ImGui::Button(c.paused ? "Resume" : "Pause")) c.paused = !c.paused;
        ImGui::SameLine();
        ImGui::BeginDisabled(!c.paused);
        actions.step = ImGui::Button("Step 1/120 s");
        ImGui::EndDisabled();
        if (ImGui::Button("Reset scene")) actions.reset = true;
        ImGui::SameLine();
        if (ImGui::Button("Clear bodies")) actions.clear = true;
        ImGui::SliderFloat("Gravity X", &c.gravityX, -20.0f, 20.0f);
        ImGui::SliderFloat("Gravity Y", &c.gravityY, -30.0f, 30.0f);
        ImGui::SliderFloat("Time scale", &c.speed, 0.1f, 2.0f, "%.2fx");
        if (ImGui::BeginCombo("Physics threads", c.threadCount == 1 ? "1 (serial)" : c.threadCount == 2 ? "2" : c.threadCount == 4 ? "4" : "8"))
        {
            for (int count : {1, 2, 4, 8})
            {
                const char* label = count == 1 ? "1 (serial)" : count == 2 ? "2" : count == 4 ? "4" : "8";
                if (ImGui::Selectable(label, c.threadCount == count)) c.threadCount = count;
            }
            ImGui::EndCombo();
        }
        ImGui::Separator();
        ImGui::TextDisabled("SPAWN CIRCLES");
        ImGui::SliderFloat("Radius (m)", &c.radius, 0.05f, 1.5f);
        ImGui::Checkbox("Static (mass = 0)", &c.staticBody);
        ImGui::BeginDisabled(c.staticBody);
        ImGui::SliderFloat("Mass (kg)", &c.mass, 0.1f, 10.0f);
        ImGui::SliderFloat("Velocity X", &c.velocityX, -15.0f, 15.0f);
        ImGui::SliderFloat("Velocity Y", &c.velocityY, -15.0f, 15.0f);
        ImGui::SliderFloat("Spin (rad/s)", &c.angularVelocity, -10.0f, 10.0f);
        ImGui::EndDisabled();
        ImGui::SliderFloat("Restitution", &c.restitution, 0.0f, 1.0f);
        ImGui::SliderInt("Batch size", &c.batchCount, 1, 1000);
        actions.spawnBatch = ImGui::Button("Spawn batch");
        ImGui::TextWrapped("Left click in the world to spawn. Polygon rendering is ready; polygon collisions are pending.");
        ImGui::Separator();
        ImGui::TextDisabled("VIEW");
        ImGui::Checkbox("Grid", &c.showGrid);
        ImGui::SameLine();
        ImGui::Checkbox("Velocity vectors", &c.showVelocity);
        ImGui::Checkbox("VSync", &c.vsync);
        if (ImGui::Button("Reset camera")) camera.reset();
        ImGui::SameLine();
        ImGui::Text("%.2fx", camera.getZoom());
        ImGui::TextWrapped("Right drag: pan | Wheel: zoom | Space: pause");
        ImGui::Separator();
        ImGui::TextDisabled("PERFORMANCE / PHYSICS");
        ImGui::Text("FPS: %.1f", ImGui::GetIO().Framerate);
        ImGui::Text("Bodies: %zu / 5000", objects.size());
        ImGui::Text("Physics: %.3f ms (%d steps)", stats.physicsMs, stats.steps);
        ImGui::Text("Render CPU: %.3f ms", stats.renderMs);
        ImGui::Text("Sim time: %.2f s", stats.simulatedSeconds);
        ImGui::Text("Energy: %.3f J", physics.totalEnergy(objects));
        Vec2 p = physics.totalMomentum(objects);
        ImGui::Text("Momentum: (%.2f, %.2f)", p.x, p.y);
        ImGui::Text("Candidates: %zu", stats.candidatePairs);
        ImGui::Text("Contacts: %zu detected / %zu resolved", stats.detectedContacts, stats.resolvedContacts);
        ImGui::TextDisabled("%zu configured threads | 120 Hz", physics.getThreadCount());
        ImGui::TextDisabled("Counts totalled over previous frame");
    }
    ImGui::End();

    // Only handle scene input when ImGui does not own the mouse/keyboard.
    ImGuiIO& io = ImGui::GetIO();
    if (!io.WantCaptureKeyboard && ImGui::IsKeyPressed(ImGuiKey_Space, false))
        c.paused = !c.paused;
    if (!io.WantCaptureMouse)
    {
        if (io.MouseWheel != 0.0f)
            camera.zoomAt(std::pow(1.15, io.MouseWheel), io.MousePos.x, io.MousePos.y);
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Right))
            camera.panPixels(io.MouseDelta.x, io.MouseDelta.y);
        if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        {
            actions.spawnAtCursor = true;
            actions.spawnPosition = camera.screenToWorld(io.MousePos.x, io.MousePos.y);
        }
    }
    return actions;
}

void GUIManager::render()
{
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}
