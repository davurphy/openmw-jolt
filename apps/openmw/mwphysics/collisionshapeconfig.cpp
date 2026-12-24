#include "collisionshapeconfig.hpp"

#include <istream>
#include <iterator>

#include <yaml-cpp/yaml.h>

#include <components/debug/debuglog.hpp>
#include <components/misc/strings/lower.hpp>
#include <components/vfs/manager.hpp>

namespace MWPhysics
{
    bool CollisionShapeConfig::load(const VFS::Manager& vfs, VFS::Path::NormalizedView path)
    {
        if (!vfs.exists(path))
        {
            Log(Debug::Warning) << "Collision shape config not found: " << path;
            return false;
        }

        try
        {
            std::string rawYaml(std::istreambuf_iterator<char>(*vfs.get(path)), {});
            YAML::Node root = YAML::Load(rawYaml);

            if (!root.IsDefined() || root.IsNull() || root.IsScalar())
            {
                Log(Debug::Error) << "Invalid YAML in collision shape config: " << path;
                return false;
            }

            // Load pattern mappings
            if (root["patterns"])
            {
                for (const auto& entry : root["patterns"])
                {
                    if (entry["pattern"] && entry["shape"])
                    {
                        PatternEntry pe;
                        pe.pattern = Misc::StringUtils::lowerCase(entry["pattern"].as<std::string>());
                        pe.shape = parseShapeType(entry["shape"].as<std::string>());
                        mPatterns.push_back(pe);
                    }
                }
            }

            // Load exact item mappings
            if (root["items"])
            {
                for (const auto& entry : root["items"])
                {
                    std::string id = entry.first.as<std::string>();
                    std::string shapeStr = entry.second.as<std::string>();
                    mExactMappings[Misc::StringUtils::lowerCase(id)] = parseShapeType(shapeStr);
                }
            }

            mLoaded = true;
            Log(Debug::Info) << "Loaded collision shape config with " << mPatterns.size()
                             << " patterns and " << mExactMappings.size() << " exact mappings";
            return true;
        }
        catch (const YAML::Exception& e)
        {
            Log(Debug::Error) << "Failed to parse collision shape config '" << path << "': " << e.what();
            return false;
        }
    }

    DynamicShapeType CollisionShapeConfig::getShapeType(std::string_view objectId) const
    {
        const std::string lowerObjectId = Misc::StringUtils::lowerCase(objectId);

        // Exact mappings win over patterns
        if (const auto it = mExactMappings.find(lowerObjectId); it != mExactMappings.end())
            return it->second;

        // Then check patterns (in order)
        for (const auto& pe : mPatterns)
        {
            if (matchesPattern(lowerObjectId, pe.pattern))
                return pe.shape;
        }

        return DynamicShapeType::Box;
    }

    bool CollisionShapeConfig::matchesPattern(const std::string& id, const std::string& pattern)
    {
        // Simple wildcard matching with * (matches any sequence of characters)
        size_t idPos = 0;
        size_t patPos = 0;
        size_t starPos = std::string::npos;
        size_t matchPos = 0;

        while (idPos < id.size())
        {
            if (patPos < pattern.size() && (pattern[patPos] == id[idPos] || pattern[patPos] == '?'))
            {
                ++idPos;
                ++patPos;
            }
            else if (patPos < pattern.size() && pattern[patPos] == '*')
            {
                starPos = patPos++;
                matchPos = idPos;
            }
            else if (starPos != std::string::npos)
            {
                patPos = starPos + 1;
                idPos = ++matchPos;
            }
            else
            {
                return false;
            }
        }

        while (patPos < pattern.size() && pattern[patPos] == '*')
            ++patPos;

        return patPos == pattern.size();
    }

    DynamicShapeType CollisionShapeConfig::parseShapeType(const std::string& typeStr)
    {
        const std::string lower = Misc::StringUtils::lowerCase(typeStr);

        if (lower == "sphere")
            return DynamicShapeType::Sphere;
        if (lower == "capsule")
            return DynamicShapeType::Capsule;
        if (lower == "cylinder")
            return DynamicShapeType::Cylinder;
        return DynamicShapeType::Box;
    }
}
