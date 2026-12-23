#version 450
layout(location=0) in vec3 v_world_position;
layout(location=1) in vec3 v_world_normal;
layout(location=2) in vec4 v_tint;
layout(location=3) in vec2 v_uv;
layout(location=0) out vec4 o_color;
layout(binding=1) uniform sampler2D u_sky_environment;
layout(binding=2) uniform sampler2D u_albedo;
layout(push_constant) uniform Push {
    vec4 camera_position;
    vec4 sun_direction;
    vec4 sun_color;
} pc;
void main()
{
    vec3 n = normalize(v_world_normal);
    vec3 view_dir = normalize(pc.camera_position.xyz - v_world_position);
    vec3 sun_dir = normalize(pc.sun_direction.xyz);
    vec3 half_dir = normalize(view_dir + sun_dir);
    bool textured = v_tint.r < 0.0;
    vec3 albedo = textured ? texture(u_albedo, v_uv).rgb : v_tint.rgb;
    float material_reflection = clamp(v_tint.a, 0.0, 1.0);
    float n_dot_l = max(dot(n, sun_dir), 0.0);
    float n_dot_v = max(dot(n, view_dir), 0.0);
    float shininess = mix(18.0, 128.0, material_reflection);
    float specular_lobe = pow(max(dot(n, half_dir), 0.0), shininess);
    vec3 reflected_dir = reflect(-view_dir, n);
    /* Avoid atan/atan2: XOST's fragment backend does not lower that GLSL.std.450 op. */
    vec2 environment_uv = vec2(
        clamp(0.5 + reflected_dir.x * 0.48, 0.0, 1.0),
        clamp(0.50 - reflected_dir.y * 0.46, 0.0, 1.0));
    vec3 environment = texture(u_sky_environment, environment_uv).rgb;
    vec3 reflected_ground = vec3(0.035, 0.045, 0.055);
    environment = mix(reflected_ground, environment,
        clamp(reflected_dir.y * 0.78 + 0.48, 0.0, 1.0));
    float fresnel = 0.035 + material_reflection * 0.82
        * pow(1.0 - n_dot_v, 5.0);
    float sun_glint = pow(max(dot(reflected_dir, sun_dir), 0.0), 144.0);
    environment += pc.sun_color.rgb * sun_glint * 2.8;
    vec3 ambient = mix(vec3(0.12, 0.13, 0.15),
        vec3(0.32, 0.38, 0.47), clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
    vec3 direct_diffuse = pc.sun_color.rgb * (0.18 + 0.88 * n_dot_l);
    vec3 diffuse = albedo * (ambient + direct_diffuse);
    vec3 direct_specular = pc.sun_color.rgb * specular_lobe
        * (0.04 + 0.68 * material_reflection) * n_dot_l;
    vec3 reflected_environment = environment
        * (fresnel + material_reflection * 0.12);
    o_color = vec4(diffuse + direct_specular + reflected_environment, 1.0);
}
