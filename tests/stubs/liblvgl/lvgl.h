#pragma once

/** Minimal LVGL stub for host AutonSelector tests. */

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

struct _lv_obj_t {
    int id = 0;
};
typedef struct _lv_obj_t lv_obj_t;

typedef struct lv_event_t {
    lv_obj_t* target = nullptr;
    void* user_data = nullptr;
} lv_event_t;

typedef void (*lv_event_cb_t)(lv_event_t*);

enum {
    LV_ALIGN_TOP_MID = 0,
    LV_ALIGN_BOTTOM_MID = 1,
    LV_EVENT_CLICKED = 7,
    LV_STATE_CHECKED = 0x01,
};

inline std::vector<lv_obj_t*>& lvglStubObjects() {
    static std::vector<lv_obj_t*> objects;
    return objects;
}

inline int lvglStubNextId() {
    static int next = 1;
    return next++;
}

inline lv_obj_t* lv_screen_active() {
    static lv_obj_t screen;
    return &screen;
}

inline std::unordered_map<lv_obj_t*, void*>& lvglUserData() {
    static std::unordered_map<lv_obj_t*, void*> data;
    return data;
}

struct LvglStubButton {
    lv_obj_t* obj = nullptr;
    std::string name;
};

struct LvglStubClick {
    lv_event_cb_t cb = nullptr;
    void* user_data = nullptr;
};

inline std::vector<LvglStubButton>& lvglStubButtons() {
    static std::vector<LvglStubButton> buttons;
    return buttons;
}

inline std::unordered_map<lv_obj_t*, LvglStubClick>& lvglStubClicks() {
    static std::unordered_map<lv_obj_t*, LvglStubClick> clicks;
    return clicks;
}

inline void lvglStubReleaseAll() {
    for (lv_obj_t* obj : lvglStubObjects()) {
        lvglUserData().erase(obj);
        lvglStubClicks().erase(obj);
        delete obj;
    }
    lvglStubObjects().clear();
    lvglStubButtons().clear();
}

inline bool lvglStubClickButton(std::size_t index) {
    if (index >= lvglStubButtons().size()) {
        return false;
    }
    lv_obj_t* button = lvglStubButtons()[index].obj;
    const auto it = lvglStubClicks().find(button);
    if (button == nullptr || it == lvglStubClicks().end() || it->second.cb == nullptr) {
        return false;
    }
    lv_event_t event;
    event.target = button;
    event.user_data = it->second.user_data;
    it->second.cb(&event);
    return true;
}

inline void lv_obj_clean(lv_obj_t*) { lvglStubReleaseAll(); }

inline lv_obj_t* lv_label_create(lv_obj_t*) {
    auto* obj = new lv_obj_t{};
    obj->id = lvglStubNextId();
    lvglStubObjects().push_back(obj);
    return obj;
}

inline void lv_label_set_text(lv_obj_t*, const char*) {}

inline void lv_obj_align(lv_obj_t*, int, int, int) {}

inline lv_obj_t* lv_list_create(lv_obj_t*) {
    auto* obj = new lv_obj_t{};
    obj->id = lvglStubNextId();
    lvglStubObjects().push_back(obj);
    return obj;
}

inline void lv_obj_set_size(lv_obj_t*, int, int) {}

inline lv_obj_t* lv_list_add_button(lv_obj_t*, const char*, const char* name) {
    auto* obj = new lv_obj_t{};
    obj->id = lvglStubNextId();
    lvglStubObjects().push_back(obj);
    lvglStubButtons().push_back(LvglStubButton{obj, name != nullptr ? name : ""});
    return obj;
}

inline void lv_obj_set_user_data(lv_obj_t* obj, void* user) {
    if (obj != nullptr) {
        lvglUserData()[obj] = user;
    }
}

inline void* lv_obj_get_user_data(lv_obj_t* obj) {
    if (obj == nullptr) {
        return nullptr;
    }
    const auto it = lvglUserData().find(obj);
    return it != lvglUserData().end() ? it->second : nullptr;
}

inline void lv_obj_add_event_cb(lv_obj_t* obj, lv_event_cb_t cb, int event, void* user) {
    if (obj == nullptr || event != LV_EVENT_CLICKED) {
        return;
    }
    lvglStubClicks()[obj] = LvglStubClick{cb, user};
}

inline lv_obj_t* lv_event_get_target(lv_event_t* event) { return event != nullptr ? event->target : nullptr; }

inline void* lv_event_get_user_data(lv_event_t* event) { return event != nullptr ? event->user_data : nullptr; }

inline void lv_obj_add_state(lv_obj_t*, int) {}

inline void lv_obj_remove_state(lv_obj_t*, int) {}

typedef enum { LV_ANIM_OFF, LV_ANIM_ON } lv_anim_enable_t;

inline void lv_obj_scroll_to_view(lv_obj_t*, lv_anim_enable_t) {}