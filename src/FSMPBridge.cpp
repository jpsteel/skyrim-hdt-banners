#include "FSMPBridge.h"
#include "BannerRuntime.h"

namespace BP {
    namespace {
        constexpr std::uint32_t requiredXmlSchema = 4;

        hdt::PluginInterface* plugin = nullptr;

        struct FrameSink : hdt::IFrameListener {
            RE::BSEventNotifyControl ProcessEvent(const hdt::PluginFrameEvent* event,
                                                  RE::BSTEventSource<hdt::PluginFrameEvent>*) override {
                hdt::BannerRuntime::GetSingleton().BeforeFrame(event && event->gamePaused);
                return RE::BSEventNotifyControl::kContinue;
            }
        };

        struct PreStepSink : hdt::IPreStepListener {
            RE::BSEventNotifyControl ProcessEvent(const hdt::PreStepEvent*,
                                                  RE::BSTEventSource<hdt::PreStepEvent>*) override {
                hdt::BannerRuntime::GetSingleton().PreStep();
                return RE::BSEventNotifyControl::kContinue;
            }
        };

        struct BeforeWriteSink : hdt::IBeforeWriteListener {
            RE::BSEventNotifyControl ProcessEvent(const hdt::PluginBeforeWriteEvent*,
                                                  RE::BSTEventSource<hdt::PluginBeforeWriteEvent>*) override {
                hdt::BannerRuntime::GetSingleton().BeforeWrite();
                return RE::BSEventNotifyControl::kContinue;
            }
        };

        struct SyncSink : hdt::IFrameSyncListener {
            RE::BSEventNotifyControl ProcessEvent(const hdt::PluginFrameSyncEvent*,
                                                  RE::BSTEventSource<hdt::PluginFrameSyncEvent>*) override {
                hdt::BannerRuntime::GetSingleton().AfterWrite();
                return RE::BSEventNotifyControl::kContinue;
            }
        };

        struct ShutdownSink : hdt::IShutdownListener {
            RE::BSEventNotifyControl ProcessEvent(const hdt::PluginShutdownEvent*,
                                                  RE::BSTEventSource<hdt::PluginShutdownEvent>*) override {
                hdt::BannerRuntime::GetSingleton().Shutdown();
                return RE::BSEventNotifyControl::kContinue;
            }
        };
    }

    hdt::PluginInterface* api() {
        return plugin;
    }

    bool loading() {
        return plugin && plugin->isLoading();
    }

    bool connect(hdt::PluginInterface* api) {
        if (plugin) {
            return true;
        }
        if (!api) {
            return false;
        }
        const auto& version = api->getVersionInfo().interfaceVersion;
        if (version.major != 2 || version.minor < 3) {
            logger::critical("hdtSMP64 plugin interface {}.{}.{} is too old; Banner Physics needs 2.3 or newer",
                             version.major, version.minor, version.patch);
            return false;
        }
        if (api->getXmlSchemaVersion() < requiredXmlSchema) {
            logger::critical("hdtSMP64 XML schema {} is too old; Banner Physics needs {}", api->getXmlSchemaVersion(),
                             requiredXmlSchema);
            return false;
        }
        static FrameSink frame;
        static PreStepSink preStep;
        static BeforeWriteSink beforeWrite;
        static SyncSink sync;
        static ShutdownSink shutdown;
        api->addListener(&preStep);
        api->addFrameListener(&frame);
        api->addBeforeWriteListener(&beforeWrite);
        api->addFrameSyncListener(&sync);
        api->addShutdownListener(&shutdown);
        plugin = api;
        logger::info("Connected to hdtSMP64 plugin interface {}.{}.{}, XML schema {}", version.major, version.minor,
                     version.patch, api->getXmlSchemaVersion());
        return true;
    }
}
