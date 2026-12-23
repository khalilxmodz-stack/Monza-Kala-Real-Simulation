#version 450
layout(location=0) in vec3 v_world_position;
layout(location=1) in vec3 v_world_normal;
layout(location=2) in vec4 v_tint;
layout(location=0) out vec4 o_color;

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

    float material_reflection = clamp(v_tint.a, 0.0, 1.0);
    float n_dot_l = max(dot(n, sun_dir), 0.0);
    float n_dot_v = max(dot(n, view_dir), 0.0);
    float shininess = mix(12.0, 112.0, material_reflection);
    float specular_lobe = pow(max(dot(n, half_dir), 0.0), shininess);
    float fresnel = 0.04 + material_reflection * 0.78
        * pow(1.0 - n_dot_v, 5.0);

    /* Analytic environment: horizon, cool sky, dark ground and the reflected sun disc. */
    vec3 reflected_dir = reflect(-view_dir, n);
    float sky_amount = clamp(reflected_dir.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 horizon = vec3(0.38, 0.45, 0.54);
    vec3 zenith = vec3(0.10, 0.24, 0.43);
    vec3 ground = vec3(0.035, 0.043, 0.052);
    vec3 environment = mix(horizon, zenith, sky_amount);
    environment = mix(environment, ground, clamp(-reflected_dir.y, 0.0, 1.0));
    float sun_glint = pow(max(dot(reflected_dir, sun_dir), 0.0), 96.0);
    environment += pc.sun_color.rgb * sun_glint * 2.4;

    vec3 ambient = mix(
        vec3(0.15, 0.16, 0.18),
        vec3(0.30, 0.36, 0.44),
        clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
    vec3 direct_diffuse = pc.sun_color.rgb * (0.20 + 0.82 * n_dot_l);
    vec3 diffuse = v_tint.rgb * (ambient + direct_diffuse);
    vec3 direct_specular = pc.sun_color.rgb * specular_lobe
        * (0.035 + 0.42 * material_reflection) * n_dot_l;
    vec3 reflected_environment = environment * fresnel;

    vec3 color = diffuse + direct_specular + reflected_environment;
    o_color = vec4(color, 1.0);
}
