R"XXX(#version 300 es

// FRAGMENT SHADER: CFBORender RGB post-processing pass. Warps the image
// rendered with an ideal pinhole camera into a distorted camera image, by
// means of a lookup table, converts high dynamic range light into colors, and
// adds Gaussian noise to each pixel channel.
// Jose Luis Blanco Claraco (C) 2026
// Part of the MRPT project

precision highp float;
precision highp int;

out vec4 fragColor;

// Image rendered by the scene pass (an sRGB texture, or linear light if hdr!=0):
uniform highp sampler2D sceneTex;

// For each output pixel, its normalized coordinates in sceneTex:
uniform highp sampler2D lutTex;
uniform int useLUT;

// High dynamic range:
uniform int hdr;
uniform int linearOutput;  // Output the light, instead of the sRGB image
uniform vec3 gains;        // Exposure and white balance
uniform int toneCurve;     // 0=clip, 1=filmic
uniform float glow;
uniform float glowFirstLevel;
// The output image shrunk by 4, with mipmaps (only used if glow>0, or to measure light):
uniform highp sampler2D reducedTex;

// If not negative, the output is the light of this mipmap level of reducedTex:
uniform int measuredLevel;

// Noise standard deviation, in [0,1] intensity units (0: disabled):
uniform float noiseStd;
uniform uint noiseSeed;
uniform uint frameIndex;

// PCG hash (Jarzynski and Olano, "Hash Functions for GPU Rendering", 2020)
uint pcgHash(uint v)
{
    uint state = v * 747796405u + 2891336453u;
    uint word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
    return (word >> 22u) ^ word;
}

// Uniform sample in (0,1), never 0 so its log() is finite:
float uniform01(inout uint state)
{
    state = pcgHash(state);
    return (float(state >> 8u) + 0.5) * (1.0 / 16777216.0);
}

vec3 linearToSRGB(vec3 c)
{
    vec3 lo = c * 12.92;
    vec3 hi = 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055;
    return mix(hi, lo, vec3(lessThanEqual(c, vec3(0.0031308))));
}

// A near linear response in the shadows, and a long soft shoulder to white, where
// colors lose part of their saturation
vec3 filmic(vec3 x)
{
    vec3 c = 1.0 - exp(-1.25 * x);
    float luminance = dot(c, vec3(0.2126, 0.7152, 0.0722));
    return mix(vec3(luminance), c, 0.88);
}

// Light around each pixel: a sum of increasingly blurred images, with four
// samples in each to hide their texels. pixel: coordinates in the output image.
vec3 surroundingLight(vec2 pixel)
{
    vec2 texel = 1.0 / vec2(textureSize(reducedTex, 0));
    vec2 uv = pixel / 4.0 * texel;
    vec3 sum = vec3(0.0);
    float sumWeights = 0.0;
    for (int i = 0; i < 5; i++)
    {
        float level = max(glowFirstLevel + float(i), 0.0);
        vec2 d = 0.75 * exp2(level) * texel;
        vec3 c = textureLod(reducedTex, uv + d, level).rgb
               + textureLod(reducedTex, uv - d, level).rgb
               + textureLod(reducedTex, uv + vec2(d.x, -d.y), level).rgb
               + textureLod(reducedTex, uv + vec2(-d.x, d.y), level).rgb;
        float weight = 1.0 / float(i + 2);
        sum += weight * 0.25 * c;
        sumWeights += weight;
    }
    return sum / sumWeights;
}

void main()
{
    ivec2 px = ivec2(gl_FragCoord.xy);

    vec3 c;
    if (measuredLevel >= 0)
    {
        c = texelFetch(reducedTex, px, measuredLevel).rgb;
        if (glow > 0.0)
        {
            float blockSize = 4.0 * exp2(float(measuredLevel));
            c = mix(c, surroundingLight(gl_FragCoord.xy * blockSize), glow);
        }
        fragColor = vec4(c, 1.0);
        return;
    }

    if (useLUT != 0)
    {
        c = texture(sceneTex, texelFetch(lutTex, px, 0).xy).rgb;
    }
    else
    {
        c = texelFetch(sceneTex, px, 0).rgb;
    }

    if (hdr != 0)
    {
        c = (isnan(c.r) || isnan(c.g) || isnan(c.b)) ? vec3(0.0) : clamp(c, 0.0, 65000.0);
        if (glow > 0.0)
        {
            c = mix(c, surroundingLight(gl_FragCoord.xy), glow);
        }
        if (linearOutput != 0)
        {
            fragColor = vec4(c, 1.0);
            return;
        }
        c *= gains;
        if (toneCurve == 1)
        {
            c = filmic(c);
        }
        c = clamp(c, 0.0, 1.0);
    }

    // sRGB textures are decoded to linear values when sampled. Encode them
    // back, so the output keeps the stored 8-bit values:
    c = linearToSRGB(c);

    if (noiseStd > 0.0)
    {
        uint state = pcgHash(uint(px.x) ^ pcgHash(uint(px.y) ^ pcgHash(frameIndex ^ pcgHash(noiseSeed))));

        // Box-Muller transform: 2 uniform samples give 2 Gaussian samples
        float r1 = sqrt(-2.0 * log(uniform01(state)));
        float a1 = 6.28318530718 * uniform01(state);
        float r2 = sqrt(-2.0 * log(uniform01(state)));
        float a2 = 6.28318530718 * uniform01(state);
        c += noiseStd * vec3(r1 * cos(a1), r1 * sin(a1), r2 * cos(a2));
    }

    fragColor = vec4(clamp(c, 0.0, 1.0), 1.0);
}
)XXX"
