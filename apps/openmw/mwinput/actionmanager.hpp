#ifndef MWINPUT_ACTIONMANAGER_H
#define MWINPUT_ACTIONMANAGER_H

#include <functional>

namespace MWInput
{
    class BindingsManager;

    class ActionManager
    {
    public:
        ActionManager(BindingsManager* bindingsManager, std::function<void()> takeScreenshot);

        void update(float dt);

        void executeAction(int action);

        bool checkAllowedToUseItems() const;

        void toggleMainMenu();
        void toggleConsole();
        void screenshot();
        void activate();
        void rest();
        void quickLoad();
        void quickSave();

        void quickKey(int index);

        void resetIdleTime();
        float getIdleTime() const { return mTimeIdle; }

        bool isSneaking() const;

        // Object grab system (Oblivion/Skyrim style)
        void onActivatePressed();
        void onActivateReleased();
        void updateGrabbedObject();

    private:
        void handleGuiArrowKey(int action);
        void tryGrabObject();

        BindingsManager* mBindingsManager;
        std::function<void()> mTakeScreenshot;

        float mTimeIdle;

        // Object grab state
        bool mActivateHeld = false;
        float mActivateHoldTime = 0.0f;
        static constexpr float sGrabHoldThreshold = 0.2f;  // Time in seconds to distinguish tap from hold
        bool mGrabAttempted = false;  // Whether we've tried to grab during this hold
    };
}
#endif
