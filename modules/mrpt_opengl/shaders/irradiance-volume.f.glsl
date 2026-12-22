R"XXX(
// "#include" file for the precomputed light in all lit fragment shaders
// Jose Luis Blanco Claraco (C) 2026
// Part of the MRPT project

// Keep in sync with mrpt::viz::CIrradianceVolume::lightAt()

uniform bool irradiance_enabled;
// One texture per color channel, with (L0, Lx, Ly, Lz) of each probe:
uniform highp sampler3D irradianceR;
uniform highp sampler3D irradianceG;
uniform highp sampler3D irradianceB;
// Free distances of each probe and flags, see packProbeVisibility() in
// CompiledViewport.cpp:
uniform highp usampler3D irradianceProbes;
uniform highp vec3 irradiance_origin;
uniform highp float irradiance_step;
uniform highp float irradiance_lookup_offset;

highp vec3 evalIrradiance(highp mat3x4 light, highp vec3 n)
{
    return max(vec4(1.0, n) * light, vec3(0.0));
}

// Interpolates the probes around a point of a surface, without those hidden by
// walls. Returns false if there are none.
bool interpolateIrradiance(highp vec3 position, highp vec3 surfaceNormal, out highp mat3x4 light)
{
    highp ivec3 size = textureSize(irradianceProbes, 0);
    highp vec3 last = vec3(size - 1);

    // The surface and the lookup points, in grid units:
    highp vec3 surface = (position - irradiance_origin) / irradiance_step;
    highp vec3 lookup = surface + irradiance_lookup_offset * surfaceNormal;
    light = mat3x4(0.0);
    if (!(all(greaterThanEqual(lookup, vec3(-0.5))) && all(lessThanEqual(lookup, last + 0.5))))
    {
        return false;
    }
    lookup = clamp(lookup, vec3(0.0), last);
    highp ivec3 cell = min(ivec3(lookup), size - 2);

    if ((texelFetch(irradianceProbes, cell, 0).r & 0x80000000u) != 0u)
    {
        // Nothing hides any of the 8 probes:
        highp vec3 uvw = (lookup + 0.5) / vec3(size);
        light = mat3x4(texture(irradianceR, uvw), texture(irradianceG, uvw), texture(irradianceB, uvw));
        return true;
    }

    const highp float VISIBILITY_RAMP = 0.1;
    highp float sumWeights = 0.0;
    for (int corner = 0; corner < 8; corner++)
    {
        ivec3 upper = ivec3(corner & 1, (corner >> 1) & 1, (corner >> 2) & 1);
        highp ivec3 probe = cell + upper;
        highp uint bits = texelFetch(irradianceProbes, probe, 0).r;
        if ((bits & 0x40000000u) == 0u)
        {
            continue; // Inside of a solid
        }
        highp vec3 fromProbe = abs(lookup - vec3(probe));
        highp float weight = (1.0 - fromProbe.x) * (1.0 - fromProbe.y) * (1.0 - fromProbe.z);

        // Neither those behind the surface:
        highp float visibility = clamp(1.0 + dot(vec3(probe) - surface, surfaceNormal) / VISIBILITY_RAMP, 0.0, 1.0);
        for (int axis = 0; axis < 3; axis++)
        {
            highp uint freeDistance = (bits >> uint(5 * (2 * axis + upper[axis]))) & 31u;
            if (freeDistance < 31u)
            {
                highp float excess = fromProbe[axis] - float(freeDistance) / 31.0;
                visibility = min(visibility, clamp(0.5 - excess / VISIBILITY_RAMP, 0.0, 1.0));
            }
        }
        // If no probe is visible, use them all:
        weight *= max(visibility, 1e-6);

        light += weight * mat3x4(
            texelFetch(irradianceR, probe, 0),
            texelFetch(irradianceG, probe, 0),
            texelFetch(irradianceB, probe, 0));
        sumWeights += weight;
    }
    if (sumWeights <= 0.0)
    {
        return false;
    }
    light /= sumWeights;
    return true;
}

// Returns false if there is no precomputed light at this position.
// diffuse: light on a white diffuse surface.
// reflection: mirrored light of a non-metallic glossy surface.
bool PrecomputedLight(
    highp vec3 position,
    highp vec3 surfaceNormal,
    highp vec3 normal,
    highp vec3 viewDirection,
    out highp vec3 diffuse,
    out highp vec3 reflection)
{
    diffuse = vec3(0.0);
    reflection = vec3(0.0);
    highp mat3x4 light;
    if (!irradiance_enabled || !interpolateIrradiance(position, surfaceNormal, light))
    {
        return false;
    }
    diffuse = evalIrradiance(light, normal);

    // Fresnel's reflectance (Schlick), stronger at grazing angles:
    highp float grazing = 1.0 - max(dot(normal, viewDirection), 0.0);
    highp float reflectance = 0.04 + 0.96 * pow(grazing, 5.0);
    reflection = reflectance * evalIrradiance(light, reflect(-viewDirection, normal));
    return true;
}
)XXX"
