R"XXX(#version 300 es

// FRAGMENT SHADER: CFBORender high dynamic range images. Shrinks the scene
// image by 4, as seen in the output image (that is, with lens distortion). The
// result is used to measure the exposure and to draw the glow. Texels beyond the
// image repeat its border.
// Jose Luis Blanco Claraco (C) 2026
// Part of the MRPT project

precision highp float;
precision highp int;

out vec4 fragColor;

// Image rendered by the scene pass (linear light):
uniform highp sampler2D sceneTex;

// For each output pixel, its normalized coordinates in sceneTex:
uniform highp sampler2D lutTex;
uniform int useLUT;

uniform ivec2 outputSize;

void main()
{
    ivec2 px0 = 4 * ivec2(gl_FragCoord.xy);

    vec3 sum = vec3(0.0);
    for (int i = 0; i < 16; i++)
    {
        ivec2 px = min(px0 + ivec2(i & 3, i >> 2), outputSize - 1);
        vec3 c = (useLUT != 0) ? textureLod(sceneTex, texelFetch(lutTex, px, 0).xy, 0.0).rgb
                               : texelFetch(sceneTex, px, 0).rgb;
        // One invalid pixel would spread to all the smaller mipmap levels:
        sum += (isnan(c.r) || isnan(c.g) || isnan(c.b)) ? vec3(0.0) : clamp(c, 0.0, 65000.0);
    }
    fragColor = vec4(sum / 16.0, 1.0);
}
)XXX"
