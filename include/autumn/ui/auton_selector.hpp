#pragma once

#include <functional>
#include <string>
#include <vector>

struct _lv_obj_t;
typedef _lv_obj_t lv_obj_t;

namespace pros {
class Controller;
}

namespace autumn {

class AutonSelector {
public:
    void addAutons(const std::string& name, std::function<void()> routine);
    [[deprecated("use addAutons")]] void addRoutine(const std::string& name, std::function<void()> routine) {
        addAutons(name, std::move(routine));
    }

    void runSelected(int index);

    // liblvgl touch menu (preferred). Idempotent — second call is a no-op.
    // Also creates a pose label updated via setPoseText().
    void showLvglMenu();

    // LLEMU text menu kept as a documented fallback (do not mix with LVGL).
    void showLlemuMenu() const;

    // Update the LVGL pose status label (no-op if menu not shown).
    void setPoseText(const char* text);

    /** Cycle selection with controller left/right while disabled (call from disabled()). */
    void pollDisabled(pros::Controller& controller);

    int selectedIndex() const { return selectedIndex_; }
    void setSelectedIndex(int index);
    const std::string& selectedName() const;

    std::size_t autonCount() const { return routines_.size(); }

private:
    void appendListButton(std::size_t index);
    void refreshSelectionVisual();
    void persistSelection() const;
    void restoreSelection();

    std::vector<std::string> names_;
    std::vector<std::function<void()>> routines_;
    std::vector<lv_obj_t*> listButtons_;
    int selectedIndex_ = 0;
    lv_obj_t* list_ = nullptr;
    lv_obj_t* poseLabel_ = nullptr;
    lv_obj_t* statusLabel_ = nullptr;
};

} // namespace autumn