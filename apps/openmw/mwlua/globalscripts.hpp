#ifndef MWLUA_GLOBALSCRIPTS_H
#define MWLUA_GLOBALSCRIPTS_H

#include <components/lua/luastate.hpp>
#include <components/lua/scriptscontainer.hpp>
#include <components/misc/constants.hpp>

#include <osg/Vec3f>

#include "object.hpp"

namespace MWLua
{

    class GlobalScripts : public LuaUtil::ScriptsContainer
    {
    public:
        GlobalScripts(LuaUtil::LuaState* lua)
            : LuaUtil::ScriptsContainer(lua, "Global")
        {
            registerEngineHandlers({
                &mObjectActiveHandlers,
                &mActorActiveHandlers,
                &mItemActiveHandlers,
                &mNewGameHandlers,
                &mPlayerAddedHandlers,
                &mOnActivateHandlers,
                &mOnUseItemHandlers,
                &mOnNewExteriorHandlers,
                &mOnPhysicsCollisionHandlers,
                &mOnPhysicsSliceHandlers,
            });
        }

        void newGameStarted() { callEngineHandlers(mNewGameHandlers); }
        void objectActive(const GObject& obj) { callEngineHandlers(mObjectActiveHandlers, obj); }
        void actorActive(const GObject& obj) { callEngineHandlers(mActorActiveHandlers, obj); }
        void itemActive(const GObject& obj) { callEngineHandlers(mItemActiveHandlers, obj); }
        void playerAdded(const GObject& obj) { callEngineHandlers(mPlayerAddedHandlers, obj); }
        void onActivate(const GObject& obj, const GObject& actor)
        {
            callEngineHandlers(mOnActivateHandlers, obj, actor);
        }
        void onUseItem(const GObject& obj, const GObject& actor, bool force)
        {
            callEngineHandlers(mOnUseItemHandlers, obj, actor, force);
        }
        void onNewExterior(const GCell& cell) { callEngineHandlers(mOnNewExteriorHandlers, cell); }
        void onPhysicsCollision(const GObject& obj, const MWWorld::Ptr& other, const osg::Vec3f& position,
            const osg::Vec3f& normal, float speed, bool hitWater)
        {
            mLua.protectedCall([&](LuaUtil::LuaView& view) {
                sol::table data = view.newTable();
                data["object"] = obj;
                if (!other.isEmpty())
                    data["other"] = GObject(other);
                data["position"] = position;
                data["normal"] = normal;
                data["speed"] = speed;
                data["speedMeters"] = speed / Constants::UnitsPerMeter;
                data["hitWater"] = hitWater;
                callEngineHandlers(mOnPhysicsCollisionHandlers, data);
            });
        }
        void onPhysicsSlice(const GObject& obj, const MWWorld::Ptr& other, const osg::Vec3f& position,
            const osg::Vec3f& normal, float speed)
        {
            mLua.protectedCall([&](LuaUtil::LuaView& view) {
                sol::table data = view.newTable();
                data["object"] = obj;
                if (!other.isEmpty())
                    data["other"] = GObject(other);
                data["position"] = position;
                data["normal"] = normal;
                data["speed"] = speed;
                data["speedMeters"] = speed / Constants::UnitsPerMeter;
                callEngineHandlers(mOnPhysicsSliceHandlers, data);
            });
        }

    private:
        EngineHandlerList mObjectActiveHandlers{ "onObjectActive" };
        EngineHandlerList mActorActiveHandlers{ "onActorActive" };
        EngineHandlerList mItemActiveHandlers{ "onItemActive" };
        EngineHandlerList mNewGameHandlers{ "onNewGame" };
        EngineHandlerList mPlayerAddedHandlers{ "onPlayerAdded" };
        EngineHandlerList mOnActivateHandlers{ "onActivate" };
        EngineHandlerList mOnUseItemHandlers{ "_onUseItem" };
        EngineHandlerList mOnNewExteriorHandlers{ "onNewExterior" };
        EngineHandlerList mOnPhysicsCollisionHandlers{ "onPhysicsCollision" };
        EngineHandlerList mOnPhysicsSliceHandlers{ "onPhysicsSlice" };
    };

}

#endif // MWLUA_GLOBALSCRIPTS_H
