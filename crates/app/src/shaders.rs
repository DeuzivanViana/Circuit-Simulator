//! GLSL 330 shaders: physically based shading (Cook-Torrance GGX), soft shadow map,
//! studio-style environment reflections, ACES tone mapping.

pub const PBR_VS: &str = r#"#version 330
in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;
uniform mat4 mvp;
uniform mat4 matModel;
uniform mat4 matNormal;
uniform mat4 lightVP;
out vec3 fragPos;
out vec2 fragUV;
out vec3 fragNormal;
out vec4 fragLight;
void main() {
    vec4 wp = matModel * vec4(vertexPosition, 1.0);
    fragPos = wp.xyz;
    fragUV = vertexTexCoord;
    fragNormal = normalize((matNormal * vec4(vertexNormal, 0.0)).xyz);
    fragLight = lightVP * wp;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
"#;

pub const PBR_FS: &str = r#"#version 330
in vec3 fragPos;
in vec2 fragUV;
in vec3 fragNormal;
in vec4 fragLight;
uniform sampler2D texture0;
uniform sampler2D shadowMap;
uniform vec4 albedoColor;
uniform float metallic;
uniform float roughness;
uniform vec3 emissive;
uniform int texMode;      // 0 none, 1 albedo, 2 unlit (screens), 3 alpha mask (labels)
uniform vec2 uvScale;
uniform vec3 viewPos;
uniform vec3 sunDir;
uniform vec3 sunColor;
uniform vec3 skyColor;
uniform vec3 groundColor;
uniform vec3 fillDir;
uniform vec3 fillColor;
uniform int shadowsOn;
uniform float shadowTexel;
uniform vec3 fogColor;
uniform float fogDensity;
out vec4 finalColor;

const float PI = 3.14159265;

float D_GGX(float NdH, float a) {
    float a2 = a * a;
    float d = NdH * NdH * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d + 1e-7);
}
float G_Smith(float NdV, float NdL, float r) {
    float k = (r + 1.0) * (r + 1.0) / 8.0;
    return (NdV / (NdV * (1.0 - k) + k)) * (NdL / (NdL * (1.0 - k) + k));
}
vec3 F_Schlick(float c, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - c, 0.0, 1.0), 5.0);
}
vec3 F_SchlickR(float c, vec3 F0, float r) {
    return F0 + (max(vec3(1.0 - r), F0) - F0) * pow(clamp(1.0 - c, 0.0, 1.0), 5.0);
}
vec3 light(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo, float met, float rough, vec3 F0) {
    vec3 H = normalize(V + L);
    float NdL = max(dot(N, L), 0.0);
    float NdV = max(dot(N, V), 1e-4);
    float NdH = max(dot(N, H), 0.0);
    float a = rough * rough;
    vec3 F = F_Schlick(max(dot(H, V), 0.0), F0);
    vec3 spec = D_GGX(NdH, a) * G_Smith(NdV, NdL, rough) * F / (4.0 * NdV * NdL + 1e-4);
    vec3 kd = (1.0 - F) * (1.0 - met);
    return (kd * albedo / PI + spec) * radiance * NdL;
}
// Soft-box studio environment used for reflections.
vec3 env(vec3 R, float rough) {
    float up = R.y * 0.5 + 0.5;
    vec3 base = mix(groundColor * 0.6, skyColor * 1.4, smoothstep(0.0, 1.0, up));
    float box = smoothstep(0.75 - rough * 0.5, 0.95, dot(R, normalize(-sunDir))) * (1.0 - rough * 0.8);
    float strip = smoothstep(0.88 - rough * 0.4, 1.0, R.y) * 0.6;
    return base + sunColor * 0.08 * box + vec3(0.9, 0.95, 1.0) * strip * (1.0 - rough);
}
float shadow(vec3 N) {
    if (shadowsOn == 0) return 1.0;
    vec3 p = fragLight.xyz / fragLight.w;
    p = p * 0.5 + 0.5;
    if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0 || p.z > 1.0) return 1.0;
    float bias = max(0.0012 * (1.0 - dot(N, normalize(-sunDir))), 0.00025);
    float s = 0.0;
    for (int x = -2; x <= 2; x++)
        for (int y = -2; y <= 2; y++) {
            float d = texture(shadowMap, p.xy + vec2(x, y) * shadowTexel).r;
            s += (p.z - bias > d) ? 0.0 : 1.0;
        }
    return s / 25.0;
}
void main() {
    vec4 base = albedoColor;
    vec2 uv = fragUV * uvScale;
    if (texMode == 2) {
        vec3 t = texture(texture0, uv).rgb * albedoColor.rgb;
        vec3 V = normalize(viewPos - fragPos);
        float fres = pow(1.0 - max(dot(normalize(fragNormal), V), 0.0), 5.0);
        vec3 c = pow(t, vec3(2.2)) * 2.4 + env(reflect(-V, normalize(fragNormal)), 0.05) * (0.04 + fres * 0.5);
        c = (c * (2.51 * c + 0.03)) / (c * (2.43 * c + 0.59) + 0.14);
        finalColor = vec4(pow(clamp(c, 0.0, 1.0), vec3(1.0 / 2.2)), 1.0);
        return;
    }
    if (texMode == 1) base *= texture(texture0, uv);
    if (texMode == 3) base.a *= texture(texture0, uv).a;
    if (base.a < 0.01) discard;
    vec3 albedo = pow(base.rgb, vec3(2.2));
    vec3 N = normalize(fragNormal);
    if (!gl_FrontFacing) N = -N;
    vec3 V = normalize(viewPos - fragPos);
    float rough = clamp(roughness, 0.05, 1.0);
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 col = light(N, V, normalize(-sunDir), sunColor, albedo, metallic, rough, F0) * shadow(N);
    col += light(N, V, normalize(-fillDir), fillColor, albedo, metallic, rough, F0);
    float NdV = max(dot(N, V), 1e-4);
    vec3 F = F_SchlickR(NdV, F0, rough);
    vec3 kd = (1.0 - F) * (1.0 - metallic);
    vec3 amb = mix(groundColor, skyColor, N.y * 0.5 + 0.5);
    col += kd * albedo * amb + F * env(reflect(-V, N), rough) * (1.0 - rough * 0.6);
    col += emissive;
    float dist = length(viewPos - fragPos);
    col = mix(fogColor, col, exp(-pow(dist * fogDensity, 2.0)));
    col = (col * (2.51 * col + 0.03)) / (col * (2.43 * col + 0.59) + 0.14);
    finalColor = vec4(pow(clamp(col, 0.0, 1.0), vec3(1.0 / 2.2)), base.a);
}
"#;

/// Depth-only pass for the shadow map.
pub const DEPTH_VS: &str = r#"#version 330
in vec3 vertexPosition;
uniform mat4 mvp;
void main() { gl_Position = mvp * vec4(vertexPosition, 1.0); }
"#;
pub const DEPTH_FS: &str = r#"#version 330
out vec4 finalColor;
void main() { finalColor = vec4(1.0); }
"#;
