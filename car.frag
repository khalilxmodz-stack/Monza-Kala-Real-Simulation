#version 450
layout(location=0) in vec3 v_normal;
layout(location=1) in vec4 v_tint;
layout(location=0) out vec4 o_color;
void main(){
    vec3 n=normalize(v_normal),light_dir=normalize(vec3(-0.35,0.82,0.44));
    float lighting=0.28+max(dot(n,light_dir),0.0)*0.72;
    o_color=vec4(v_tint.rgb*lighting,v_tint.a);
}
