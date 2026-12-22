R"XXX(#version 310 es

// FRAGMENT SHADER: Averages the samples of a multisampled image with high
// dynamic range. A plain average would leave jagged edges next to very bright
// areas, since one bright sample is enough to saturate the pixel. Hence samples
// are averaged as they will be in the final image, after the tone curve, which
// is undone at the end because it is applied in a later pass.
// Jose Luis Blanco Claraco (C) 2026
// Part of the MRPT project

precision highp float;
precision highp int;
precision highp sampler2DMS;

uniform sampler2DMS samplesTex;
uniform int sampleCount;
uniform vec3 gains;     // Exposure, white balance and glow
uniform int toneCurve;  // 0=clip, 1=filmic

out highp vec4 fragColor;

// As in the post-processing pass, without its mix of channels: being linear, it
// does not change the average.
vec3 curve(vec3 x)
{
    return toneCurve == 1 ? 1.0 - exp(-1.25 * x) : min(x, 1.0);
}

vec3 inverseCurve(vec3 y)
{
    // The limit is white in 8-bit images
    return toneCurve == 1 ? -log(1.0 - min(y, 0.9999)) / 1.25 : y;
}

void main()
{
    ivec2 px = ivec2(gl_FragCoord.xy);
    vec3 sum = vec3(0.0);
    for (int i = 0; i < sampleCount; i++)
    {
        // Colors may be extrapolated below zero in samples at the edges of triangles
        sum += curve(max(texelFetch(samplesTex, px, i).rgb, 0.0) * gains);
    }
    fragColor = vec4(inverseCurve(sum / float(sampleCount)) / gains, 1.0);
}
)XXX"
