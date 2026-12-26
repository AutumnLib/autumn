#include "autumn/ui/auton_selector.hpp"

#include "liblvgl/lvgl.h"
#include "pros/llemu.hpp"
#include "pros/misc.hpp"

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>

namespace autumn {

namespace {

const std::string kEmptyName{};
#ifdef AUTUMN_HOST_TEST
constexpr const char* kSdSelectionPath = "autumn_host_auton.txt";
#else
constexpr const char* kSdSelectionPath = "/usd/autumn_auton.txt";
#endif

void onRouteClicked(lv_event_t* event) {
    auto* selector = static_cast<AutonSelector*>(lv_event_get_user_data(event));
    lv_obj_t* button = static_cast<lv_obj_t*>(lv_event_get_target(event));
    if (selector == nullptr || button == nullptr) {
        return;
    }
    const auto index = static_cast<int>(reinterpret_cast<std::intptr_t>(lv_obj_get_user_data(button)));
    selector->setSelectedIndex(index);
}

} // namespace

void AutonSelector::addAutons(const std::string& name, std::function<void()> routine) {
    names_.push_back(name);
    routines_.push_back(std::move(routine));
    if (list_ != nullptr) {
        appendListButton(names_.size() - 1);
        refreshSelectionVisual();
    }
}

void AutonSelector::runSelected(int index) {
    if (index < 0 || index >= static_cast<int>(routines_.size())) {
        return;
    }
    selectedIndex_ = index;
    routines_[static_cast<std::size_t>(index)]();
}

void AutonSelector::showLlemuMenu() const {
    pros::lcd::clear();
    pros::lcd::set_text(0, "Autumn Auton Selector");
    for (std::size_t i = 0; i < names_.size() && i < 6; ++i) {
        char line[32];
        std::snprintf(line, sizeof(line), "%c %s", (static_cast<int>(i) == selectedIndex_) ? '>' : ' ',
                      names_[i].c_str());
        pros::lcd::set_text(static_cast<std::int32_t>(i + 1), line);
    }
}

void AutonSelector::appendListButton(std::size_t index) {
    if (list_ == nullptr || index >= names_.size()) {
        return;
    }
    lv_obj_t* button = lv_list_add_button(list_, nullptr, names_[index].c_str());
    lv_obj_set_user_data(button, reinterpret_cast<void*>(static_cast<std::intptr_t>(index)));
    lv_obj_add_event_cb(button, onRouteClicked, LV_EVENT_CLICKED, this);
    if (listButtons_.size() <= index) {
        listButtons_.resize(index + 1, nullptr);
    }
    listButtons_[index] = button;
}

void AutonSelector::refreshSelectionVisual() {
    if (statusLabel_ != nullptr) {
        if (names_.empty()) {
            lv_label_set_text(statusLabel_, "Autumn Auton Selector");
        } else {
            const std::size_t idx = static_cast<std::size_t>(selectedIndex_);
            if (selectedIndex_ >= 0 && selectedIndex_ < static_cast<int>(names_.size())) {
                const std::string text = "Selected: " + names_[idx];
                lv_label_set_text(statusLabel_, text.c_str());
            }
        }
    }

    for (std::size_t i = 0; i < listButtons_.size(); ++i) {
        lv_obj_t* button = listButtons_[i];
        if (button == nullptr) {
            continue;
        }
        if (static_cast<int>(i) == selectedIndex_) {
            lv_obj_add_state(button, LV_STATE_CHECKED);
            lv_obj_scroll_to_view(button, LV_ANIM_OFF);
        } else {
            lv_obj_remove_state(button, LV_STATE_CHECKED);
        }
    }
}

void AutonSelector::persistSelection() const {
    if (selectedIndex_ < 0 || selectedIndex_ >= static_cast<int>(names_.size())) {
        return;
    }
    if (pros::usd::is_installed() == 0) {
        return;
    }
    std::ofstream out(kSdSelectionPath, std::ios::trunc);
    if (!out) {
        std::printf("AutonSelector: could not write %s\n", kSdSelectionPath);
        return;
    }
    out << names_[static_cast<std::size_t>(selectedIndex_)] << '\n';
}

void AutonSelector::restoreSelection() {
    if (pros::usd::is_installed() == 0 || names_.empty()) {
        return;
    }
    std::ifstream in(kSdSelectionPath);
    if (!in) {
        std::printf("AutonSelector: could not read %s\n", kSdSelectionPath);
        return;
    }
    std::string saved;
    std::getline(in, saved);
    if (!saved.empty() && saved.back() == '\r') {
        saved.pop_back();
    }
    if (saved.empty()) {
        return;
    }
    for (std::size_t i = 0; i < names_.size(); ++i) {
        if (names_[i] == saved) {
            selectedIndex_ = static_cast<int>(i);
            return;
        }
    }
}

void AutonSelector::showLvglMenu() {
    if (list_ != nullptr) {
        return;
    }

    lv_obj_t* screen = lv_screen_active();
    lv_obj_clean(screen);

    statusLabel_ = lv_label_create(screen);
    lv_label_set_text(statusLabel_, "Autumn Auton Selector");
    lv_obj_align(statusLabel_, LV_ALIGN_TOP_MID, 0, 4);

    poseLabel_ = lv_label_create(screen);
    lv_label_set_text(poseLabel_, "X: -- Y: -- Theta: --");
    lv_obj_align(poseLabel_, LV_ALIGN_TOP_MID, 0, 28);

    list_ = lv_list_create(screen);
    lv_obj_set_size(list_, 460, 180);
    lv_obj_align(list_, LV_ALIGN_BOTTOM_MID, 0, -8);

    listButtons_.clear();
    listButtons_.resize(names_.size(), nullptr);
    for (std::size_t i = 0; i < names_.size(); ++i) {
        appendListButton(i);
    }

    restoreSelection();
    if (selectedIndex_ < 0 || selectedIndex_ >= static_cast<int>(names_.size())) {
        selectedIndex_ = names_.empty() ? 0 : 0;
    }
    refreshSelectionVisual();
}

void AutonSelector::setPoseText(const char* text) {
    if (poseLabel_ != nullptr && text != nullptr) {
        lv_label_set_text(poseLabel_, text);
    }
}

void AutonSelector::pollDisabled(pros::Controller& controller) {
    if (names_.empty()) {
        return;
    }
    const int count = static_cast<int>(names_.size());
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
        const int next = (selectedIndex_ + count - 1) % count;
        setSelectedIndex(next);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        const int next = (selectedIndex_ + 1) % count;
        setSelectedIndex(next);
    }
}

void AutonSelector::setSelectedIndex(int index) {
    if (index < 0 || index >= static_cast<int>(names_.size())) {
        return;
    }
    if (index == selectedIndex_) {
        refreshSelectionVisual();
        return;
    }
    selectedIndex_ = index;
    refreshSelectionVisual();
    persistSelection();
}

const std::string& AutonSelector::selectedName() const {
    if (selectedIndex_ < 0 || selectedIndex_ >= static_cast<int>(names_.size())) {
        return kEmptyName;
    }
    return names_[static_cast<std::size_t>(selectedIndex_)];
}

} // namespace autumn