R"XXX(// #version 300 es (already in the included header)

// FRAGMENT SHADER: Default shader for MRPT CRenderizable objects (textured)
// Jose Luis Blanco Claraco (C) 2019-2026
// Part of the MRPT project

// Multi-light support (up to 8 lights)
#define MAX_LIGHTS 8

uniform int num_lights;
uniform int light_type[MAX_LIGHTS];       // 0=directional, 1=point, 2=spot
uniform mediump vec3 light_color[MAX_LIGHTS];
uniform mediump float light_diffuse[MAX_LIGHTS];
uniform mediump float light_specular[MAX_LIGHTS];
uniform highp vec3 light_direction[MAX_LIGHTS];
uniform highp vec3 light_position[MAX_LIGHTS];
uniform highp vec3 light_attenuation[MAX_LIGHTS]; // (constant, linear, quadratic)
uniform highp float light_range[MAX_LIGHTS]; // 0=unlimited
uniform mediump vec2 light_spot_cutoff[MAX_LIGHTS]; // (cos_inner, cos_outer)

uniform mediump float light_ambient;
uniform lowp vec3 ambient_sky_color;
uniform lowp vec3 ambient_ground_color;

uniform lowp sampler2D textureSampler;
uniform mediump float alphaCutoff; // >0: cutout, <0: opaque, 0: blend
uniform lowp sampler2D normalMapSampler;
uniform lowp sampler2D emissiveMapSampler;
// Detail maps, tiled at frag_detailUV (see assignDetailMap()):
uniform bool detailMapEnabled;
uniform mediump sampler2D detailMapSampler;
uniform bool detailNormalMapEnabled;
uniform mediump sampler2D detailNormalMapSampler;
uniform highp vec3 cam_position;
// Unit vector towards an orthogonal camera, or zero for projective ones: the
// view direction is then the same for all fragments.
uniform highp vec3 cam_ortho_view_dir;
uniform lowp float materialSpecular;
uniform highp float materialSpecularExponent;
uniform mediump vec3 materialEmissive;

uniform bool fog_enabled;
uniform lowp vec3 fog_color;
uniform highp float fog_near;
uniform highp float fog_far;
uniform int fog_mode;
uniform highp float fog_density;

uniform bool ssao_enabled;
uniform mediump sampler2D ssaoTexture;
uniform highp vec2 ssao_viewport_origin; // Pixels: ssaoTexture only covers the viewport
uniform mediump float ssao_power;
uniform mediump float ssao_ambient_floor;

in highp vec3 frag_position, frag_normal;
in mediump vec2 frag_UV; // Interpolated values from the vertex shaders
in lowp vec4 frag_vertexColor;
in highp vec4 frag_tangent;
in highp vec2 frag_detailUV;

out mediump vec4 color;

void main()
{
    highp vec3 N = normalize(frag_normal);

    // Normal mapping via TBN matrix
    highp vec3 T = normalize(frag_tangent.xyz);
    // Re-orthogonalize T with respect to N (Gram-Schmidt)
    T = normalize(T - dot(T, N) * N);
    highp vec3 B = cross(N, T) * frag_tangent.w;
    highp mat3 TBN = mat3(T, B, N);

    // Sample normal map: decode from [0,1] to [-1,1]
    highp vec3 tangentNormal = texture(normalMapSampler, frag_UV).rgb * 2.0 - 1.0;
    // Texture images have their first row at v=0, so the image "up" direction
    // (+Y in OpenGL-convention normal maps) runs along -v:
    tangentNormal.y = -tangentNormal.y;
    if (detailNormalMapEnabled)
    {
        highp vec3 detailNormal = texture(detailNormalMapSampler, frag_detailUV).rgb * 2.0 - 1.0;
        detailNormal.y = -detailNormal.y;
        // Reoriented normal mapping: rotate the detail normal by the rotation
        // that takes (0,0,1) to the main normal.
        highp vec3 t = normalize(tangentNormal) + vec3(0.0, 0.0, 1.0);
        highp vec3 u = normalize(detailNormal) * vec3(-1.0, -1.0, 1.0);
        tangentNormal = t * dot(t, u) / max(t.z, 1e-4) - u;
    }
    highp vec3 normal = normalize(TBN * tangentNormal);

    highp vec3 viewDirection = dot(cam_ortho_view_dir, cam_ortho_view_dir) > 0.0
        ? cam_ortho_view_dir : normalize(cam_position - frag_position);
    // Light the side facing the camera, e.g. the bottom of a plane seen from
    // below. Decided with the geometric normal (not the normal map), and not
    // with gl_FrontFacing, since not all meshes have a consistent winding:
    if (dot(frag_normal, viewDirection) < 0.0)
    {
        normal = -normal;
        N = -N;
    }

    // Hemisphere ambient
    mediump vec3 ambientColor = mix(ambient_ground_color, ambient_sky_color, 0.5 + 0.5 * normal.z);
    mediump float ao_raw = ssao_enabled ? pow(texture(ssaoTexture, (gl_FragCoord.xy - ssao_viewport_origin) / vec2(textureSize(ssaoTexture, 0))).r, ssao_power) : 1.0;
    mediump float ao = mix(ssao_ambient_floor, 1.0, ao_raw);
    mediump vec3 totalDiffuse = ao * light_ambient * ambientColor;
    mediump vec3 totalSpecular = vec3(0.0);

    // Precomputed light, instead of the ambient one:
    highp vec3 bakedDiffuse;
    highp vec3 bakedReflection;
    if (PrecomputedLight(frag_position, N, normal, viewDirection, bakedDiffuse, bakedReflection))
    {
        totalDiffuse = ao * bakedDiffuse;
        totalSpecular = ao * materialSpecular * bakedReflection;
    }

    for (int i = 0; i < num_lights; i++)
    {
        highp vec3 lightDir;
        mediump float attenuation = 1.0;

        if (light_type[i] == 0) {
            lightDir = -light_direction[i];
        } else {
            highp vec3 toLight = light_position[i] - frag_position;
            highp float dist = length(toLight);
            lightDir = toLight / dist;
            attenuation = 1.0 / (light_attenuation[i].x + light_attenuation[i].y * dist + light_attenuation[i].z * dist * dist);
            if (light_range[i] > 0.0) {
                // Smooth window reaching exactly zero at the light range
                highp float r = dist / light_range[i];
                mediump float w = clamp(1.0 - r * r * r * r, 0.0, 1.0);
                attenuation *= w * w;
            }

            if (light_type[i] == 2) {
                mediump float theta = dot(lightDir, -light_direction[i]);
                mediump float epsilon = light_spot_cutoff[i].x - light_spot_cutoff[i].y;
                mediump float spotIntensity = clamp((theta - light_spot_cutoff[i].y) / epsilon, 0.0, 1.0);
                attenuation *= spotIntensity;
            }
        }

        highp float diff = max(dot(normal, lightDir), 0.0);
        totalDiffuse += attenuation * diff * light_diffuse[i] * light_color[i];

        highp vec3 halfVector = normalize(viewDirection + lightDir);
        highp float specAmount = pow(max(dot(normal, halfVector), 0.0), materialSpecularExponent);
        // Weighted by N.L like the diffuse term, so lights at grazing angles do not
        // leave bright highlights on surfaces they barely light:
        mediump float specular_factor = diff * specAmount * materialSpecular * light_specular[i];
        totalSpecular += attenuation * specular_factor * light_color[i];
    }

    // material texture color modulated by vertex color:
    mediump vec4 texCol = texture(textureSampler, frag_UV) * frag_vertexColor;
    if (detailMapEnabled)
    {
        // A detail value of 0.5 keeps the color:
        texCol.rgb *= 2.0 * texture(detailMapSampler, frag_detailUV).rgb;
    }
    // alphaCutoff > 0: cutout (discard, and keep the rest opaque);
    // < 0: opaque; 0: alpha blending.
    if (texCol.a < alphaCutoff)
    {
        discard;
    }
    if (alphaCutoff != 0.0)
    {
        texCol.a = 1.0;
    }

    mediump vec3 litColor = materialEmissive * texture(emissiveMapSampler, frag_UV).rgb + texCol.rgb * totalDiffuse + totalSpecular;

    if (fog_enabled) {
        highp float dist = length(cam_position - frag_position);
        mediump float fogFactor;
        if (fog_mode == 1)
            fogFactor = exp(-fog_density * dist);
        else if (fog_mode == 2)
            fogFactor = exp(-fog_density * fog_density * dist * dist);
        else
            fogFactor = clamp((fog_far - dist) / (fog_far - fog_near), 0.0, 1.0);
        litColor = mix(fog_color, litColor, fogFactor);
    }

    color = vec4(litColor, texCol.a);
}

)XXX"
