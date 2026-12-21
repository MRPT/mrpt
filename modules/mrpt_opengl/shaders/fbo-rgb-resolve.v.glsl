R"XXX(#version 310 es

// VERTEX SHADER: Full-screen triangle for the average of the samples of
// CFBORender images. Both shaders of a program must have the same version.
// Jose Luis Blanco Claraco (C) 2026
// Part of the MRPT project

void main()
{
    mediump vec2 pos = vec2(
        float((gl_VertexID & 1) << 2) - 1.0,
        float((gl_VertexID & 2) << 1) - 1.0
    );
    gl_Position = vec4(pos, 0.0, 1.0);
}
)XXX"
