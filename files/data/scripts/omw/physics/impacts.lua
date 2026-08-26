local core = require('openmw.core')
local types = require('openmw.types')
local vfs = require('openmw.vfs')

local unitsPerMeter = 69.99125109
local soundSpeed = 0.45 * unitsPerMeter
local breakSpeed = 2.0 * unitsPerMeter
local smashSpeed = 5.0 * unitsPerMeter
local bottleHp = 5
local soundCooldown = 0.12

local emptyBottleSuffixes = { '02', '06', '09', '11' }

local materialSounds = {}
local waterSounds = {}
local lastSoundAt = {}
local remainingHp = {}

local function cleanSoundName(filePath)
    local filename = filePath:match('([^/\\]+)$') or filePath
    local name = filename:gsub('%.wav$', ''):gsub('%.ogg$', '')
    name = name:gsub('__.+$', '')
    return name:lower()
end

local function collectSounds(prefix, into)
    for filePath in vfs.pathsWithPrefix(prefix) do
        if filePath:find('%.wav$') or filePath:find('%.ogg$') then
            local key = cleanSoundName(filePath)
            into[key] = into[key] or {}
            table.insert(into[key], filePath)
        end
    end
end

collectSounds('sounds/physics', materialSounds)
for filePath in vfs.pathsWithPrefix('sound/Fx/impact/Water') do
    if filePath:find('%.wav$') or filePath:find('%.ogg$') then
        table.insert(waterSounds, filePath)
    end
end

local vanillaByMaterial = {
    glass = 'Item Potion Down',
    ceramic = 'Item Misc Down',
    metal = 'Item Weapon Blunt Down',
    wood = 'Item Misc Down',
    stone = 'DefaultLand',
    dirt = 'Body Fall Small',
    book = 'Item Book Down',
    paper = 'Item Book Down',
    fabric = 'Item Clothes Down',
    organic = 'Body Fall Small',
}

local function guessMaterial(object)
    if not object then
        return 'dirt'
    end
    if types.Potion.objectIsInstance(object) then
        return 'glass'
    end
    if types.Book.objectIsInstance(object) then
        local model = ''
        local rec = object.type.record(object)
        if rec and rec.model then
            model = rec.model:lower()
        end
        if model:find('scroll') or model:find('parchment') then
            return 'paper'
        end
        return 'book'
    end

    local rec = object.type and object.type.record and object.type.record(object)
    local model = rec and rec.model and rec.model:lower() or ''
    local id = (object.recordId or ''):lower()
    local text = model .. ' ' .. id
    if text:find('bottle') or text:find('glass') or text:find('flask') or text:find('potion') then
        return 'glass'
    end
    if text:find('soulgem') or text:find('soul gem') then
        return 'soulgem'
    end
    if text:find('ceramic') or text:find('_pot_') or text:find('bowl') or text:find('cup') then
        return 'ceramic'
    end
    if text:find('wood') or text:find('barrel') or text:find('chest') or text:find('crate') then
        return 'wood'
    end
    if text:find('metal') or text:find('iron') or text:find('steel') or text:find('silver') then
        return 'metal'
    end
    if text:find('stone') or text:find('rock') then
        return 'stone'
    end
    if types.Clothing.objectIsInstance(object) then
        return 'fabric'
    end
    if types.Ingredient.objectIsInstance(object) then
        return 'organic'
    end
    if types.Weapon.objectIsInstance(object) or types.Armor.objectIsInstance(object) then
        return 'metal'
    end
    return 'dirt'
end

local function pick(list)
    if not list or #list == 0 then
        return nil
    end
    return list[math.random(#list)]
end

local function playFile(object, file, volume, pitch)
    if not file then
        return false
    end
    return pcall(core.sound.playSoundFile3d, file, object, {
        volume = volume,
        pitch = pitch,
        loop = false,
    })
end

local function playId(object, soundId, volume, pitch)
    if not soundId then
        return false
    end
    return pcall(core.sound.playSound3d, soundId, object, {
        volume = volume,
        pitch = pitch,
        loop = false,
    })
end

local function playMaterial(object, material, volume, pitch)
    material = string.lower(material or 'dirt')
    local files = materialSounds[material]
    if playFile(object, pick(files), volume, pitch) then
        return true
    end
    return playId(object, vanillaByMaterial[material] or 'Body Fall Small', volume, pitch)
end

local function playCutMaterial(object, material, volume, pitch)
    material = string.lower(material or 'dirt')
    if playFile(object, pick(materialSounds[material .. '_cut']), volume, pitch) then
        return true
    end
    if playFile(object, pick(materialSounds[material .. '_slice']), volume, pitch) then
        return true
    end
    if playFile(object, pick(materialSounds[material .. '_crash']), volume, pitch) then
        return true
    end
    return playMaterial(object, material, volume, pitch)
end

local function modelBaseName(object)
    local rec = object.type and object.type.record and object.type.record(object)
    local model = rec and rec.model or ''
    local name = model:match('([^/\\]+)$') or model
    name = name:gsub('^x', ''):gsub('%.nif$', '')
    return name:lower()
end

local function isBreakableBottle(object)
    if not object or not object:isValid() then
        return false
    end
    if types.Potion.objectIsInstance(object) then
        return true
    end
    if not types.Miscellaneous.objectIsInstance(object) then
        return false
    end
    local name = modelBaseName(object)
    if not name:find('misc_com_bottle') then
        return false
    end
    for _, index in ipairs(emptyBottleSuffixes) do
        if name:match('_' .. index .. '$') then
            return false
        end
    end
    return true
end

local function volumeForSpeed(speedMeters)
    return math.max(0.2, math.min(1.6, 0.2 + speedMeters * 0.4))
end

local function onPhysicsCollision(data)
    local object = data.object
    if not object or not object:isValid() or object.count == 0 then
        return
    end
    if data.speed < soundSpeed then
        return
    end

    local now = core.getRealTime()
    local last = lastSoundAt[object.id]
    if last and now - last < soundCooldown then
        return
    end
    lastSoundAt[object.id] = now

    local speedMeters = data.speedMeters or (data.speed / unitsPerMeter)
    local volume = volumeForSpeed(speedMeters)
    local pitch = 0.9 + math.random() * 0.2

    if data.hitWater then
        if not playFile(object, pick(waterSounds), volume, pitch) then
            playId(object, 'DefaultLandWater', volume, pitch)
        end
        return
    end

    local objMat = guessMaterial(object)
    local otherMat = guessMaterial(data.other)
    playMaterial(object, objMat, volume, pitch)
    if data.other and otherMat ~= objMat then
        playMaterial(object, otherMat, volume * 0.7, pitch)
    end

    if not isBreakableBottle(object) then
        return
    end
    if data.speed < breakSpeed then
        return
    end

    local hp = remainingHp[object.id] or bottleHp
    if data.speed >= smashSpeed then
        hp = 0
    else
        hp = hp - 1
    end
    remainingHp[object.id] = hp
    if hp > 0 then
        return
    end

    remainingHp[object.id] = nil
    playMaterial(object, (objMat .. '_crash'), math.min(1.8, volume + 0.3), pitch)
    playFile(object, 'sounds/physics/extra/liquid_spill.wav', volume, 1.0)
    object:remove()
end

local function onPhysicsSlice(data)
    local object = data.object
    if not object or not object:isValid() or object.count == 0 then
        return
    end

    local now = core.getRealTime()
    local last = lastSoundAt[object.id]
    if last and now - last < soundCooldown then
        return
    end
    lastSoundAt[object.id] = now

    local speedMeters = data.speedMeters or ((data.speed or 0) / unitsPerMeter)
    local volume = math.max(0.45, volumeForSpeed(speedMeters) + 0.25)
    local pitch = 0.95 + math.random() * 0.15

    local objMat = guessMaterial(object)
    playCutMaterial(object, objMat, volume, pitch)
end

return {
    engineHandlers = {
        onPhysicsCollision = onPhysicsCollision,
        onPhysicsSlice = onPhysicsSlice,
    },
}
