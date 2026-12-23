#version 450
layout(location=0) in vec2 v_uv;
layout(binding=1) uniform sampler2D sky_image;
layout(location=0) out vec4 o_color;
void main()
{
    o_color = texture(sky_image, v_uv);
}
