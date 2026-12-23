#version 450
layout(location=0) in vec3 a_position;
layout(location=1) in vec3 a_normal;
layout(location=2) in vec2 a_uv;
layout(location=0) out vec3 v_world_position;
layout(location=1) out vec3 v_world_normal;
layout(location=2) out vec4 v_tint;
layout(location=3) out vec2 v_uv;
layout(push_constant) uniform Push {
    mat4 mvp;
    mat4 model;
    vec4 tint;
} pc;
void main()
{
    vec4 world_position = pc.model * vec4(a_position, 1.0);
    gl_Position = pc.mvp * vec4(a_position, 1.0);
    v_world_position = world_position.xyz;
    v_world_normal = normalize(mat3(pc.model) * a_normal);
    v_tint = pc.tint;
    v_uv = a_uv;
}
