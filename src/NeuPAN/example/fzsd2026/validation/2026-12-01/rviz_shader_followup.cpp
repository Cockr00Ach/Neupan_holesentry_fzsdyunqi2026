// Headless EGL shader regression: no desktop windows, screenshots or ROS nodes.
// g++ -std=c++17 rviz_shader_followup.cpp -lEGL -lGL -o /tmp/rviz_shader_followup
// MESA_GL_VERSION_OVERRIDE=3.3 /tmp/rviz_shader_followup
#define GL_GLEXT_PROTOTYPES
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>
#include <array>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

std::string quote(const std::string &s) {
  std::string out="\"";
  for (char c:s) { if(c=='\n') out+="\\n"; else if(c=='\r') out+="\\r";
    else { if(c=='\\'||c=='\"') out+='\\';out+=c; } }
  return out+'\"';
}
std::string read(const std::string &path) {
  std::ifstream f(path);if(!f) throw std::runtime_error("missing shader: "+path);
  return std::string(std::istreambuf_iterator<char>(f),{});
}
std::string log(GLuint obj,bool program) {
  GLint length=0;if(program)glGetProgramiv(obj,GL_INFO_LOG_LENGTH,&length);
  else glGetShaderiv(obj,GL_INFO_LOG_LENGTH,&length);
  std::string out(length,'\0');GLsizei used=0;
  if(length) { if(program)glGetProgramInfoLog(obj,length,&used,out.data());
    else glGetShaderInfoLog(obj,length,&used,out.data()); }
  out.resize(used);return out;
}
GLuint shader(GLenum type,const std::string &source) {
  GLuint id=glCreateShader(type);const char *text=source.c_str();
  glShaderSource(id,1,&text,nullptr);glCompileShader(id);GLint ok=0;
  glGetShaderiv(id,GL_COMPILE_STATUS,&ok);
  if(!ok)throw std::runtime_error(log(id,false));return id;
}
GLuint program(const std::string &vs,const std::string &fs) {
  GLuint p=glCreateProgram(),v=shader(GL_VERTEX_SHADER,vs),f=shader(GL_FRAGMENT_SHADER,fs);
  glAttachShader(p,v);glAttachShader(p,f);glBindAttribLocation(p,8,"uv0");
  glLinkProgram(p);GLint ok=0;glGetProgramiv(p,GL_LINK_STATUS,&ok);
  if(!ok)throw std::runtime_error(log(p,true));
  glDeleteShader(v);glDeleteShader(f);return p;
}
bool validate(GLuint p) {
  glValidateProgram(p);GLint ok=0;glGetProgramiv(p,GL_VALIDATE_STATUS,&ok);return ok;
}
int sampler(GLuint p,const char *name) {
  GLint val=-1;glGetUniformiv(p,glGetUniformLocation(p,name),&val);return val;
}
std::vector<unsigned char> render(GLuint p) {
  const float pos[]={-1,-1,1,-1,-1,1,1,1};
  const float uv[]={0,0,1,0,0,1,1,1};
  glViewport(0,0,16,16);glClearColor(1,0,1,1);glClear(GL_COLOR_BUFFER_BIT);
  glUseProgram(p);glUniform1f(glGetUniformLocation(p,"alpha"),1.f);
  glMatrixMode(GL_PROJECTION);glLoadIdentity();glMatrixMode(GL_MODELVIEW);glLoadIdentity();
  glEnableClientState(GL_VERTEX_ARRAY);glVertexPointer(2,GL_FLOAT,0,pos);
  glEnableVertexAttribArray(8);glVertexAttribPointer(8,2,GL_FLOAT,GL_FALSE,0,uv);
  glDrawArrays(GL_TRIANGLE_STRIP,0,4);glFinish();
  std::vector<unsigned char> pixels(16*16*4);glReadPixels(0,0,16,16,GL_RGBA,GL_UNSIGNED_BYTE,pixels.data());
  glDisableVertexAttribArray(8);glDisableClientState(GL_VERTEX_ARRAY);return pixels;
}
int main(int argc,char **argv) {
  try {
    const auto getDisplay=reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if(!getDisplay)throw std::runtime_error("surfaceless EGL unavailable");
    EGLDisplay display=getDisplay(EGL_PLATFORM_SURFACELESS_MESA,EGL_DEFAULT_DISPLAY,nullptr);
    EGLint major=0,minor=0;if(!eglInitialize(display,&major,&minor))throw std::runtime_error("eglInitialize failed");
    if(!eglBindAPI(EGL_OPENGL_API))throw std::runtime_error("desktop OpenGL unavailable");
    EGLint attrs[]={EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,
      EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_ALPHA_SIZE,8,EGL_NONE};
    EGLConfig config;EGLint count=0;if(!eglChooseConfig(display,attrs,&config,1,&count)||!count)throw std::runtime_error("no EGL config");
    EGLint size[]={EGL_WIDTH,16,EGL_HEIGHT,16,EGL_NONE};
    EGLSurface surface=eglCreatePbufferSurface(display,config,size);
    EGLContext context=eglCreateContext(display,config,EGL_NO_CONTEXT,nullptr);
    if(!eglMakeCurrent(display,surface,surface,context))throw std::runtime_error("eglMakeCurrent failed");
    glDisable(GL_DITHER);glPixelStorei(GL_UNPACK_ALIGNMENT,1);glPixelStorei(GL_PACK_ALIGNMENT,1);
    std::array<unsigned char,256> image;std::array<unsigned char,1024> palette;
    for(int i=0;i<256;i++) {
      image[i]=i;unsigned char gray=i<=100 ? 255-(255*i)/100 : (i==255 ? 205 : 0);
      palette[4*i]=palette[4*i+1]=palette[4*i+2]=gray;palette[4*i+3]=255;
    }
    GLuint textures[2];glGenTextures(2,textures);
    glActiveTexture(GL_TEXTURE0);glBindTexture(GL_TEXTURE_2D,textures[0]);
    glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D,0,GL_LUMINANCE8,16,16,0,GL_LUMINANCE,GL_UNSIGNED_BYTE,image.data());
    glActiveTexture(GL_TEXTURE1);glBindTexture(GL_TEXTURE_1D,textures[1]);
    glTexParameteri(GL_TEXTURE_1D,GL_TEXTURE_MIN_FILTER,GL_NEAREST);glTexParameteri(GL_TEXTURE_1D,GL_TEXTURE_MAG_FILTER,GL_NEAREST);
    glTexImage1D(GL_TEXTURE_1D,0,GL_RGBA8,256,0,GL_RGBA,GL_UNSIGNED_BYTE,palette.data());
    const std::string base="/opt/ros/humble/share/rviz_rendering/ogre_media/materials/glsl120/";
    std::string vs=read(base+"indexed_8bit_image.vert"),fs=read(base+"indexed_8bit_image.frag");
    GLuint old=program(vs,fs);bool oldBefore=validate(old);std::string oldLog=log(old,true);
    int oldUnits[2]={sampler(old,"eight_bit_image"),sampler(old,"palette")};
    glUseProgram(old);glUniform1i(glGetUniformLocation(old,"eight_bit_image"),0);glUniform1i(glGetUniformLocation(old,"palette"),1);
    bool oldAfter=validate(old);auto oldPixels=render(old);
    std::string patched=fs;
    patched.replace(patched.find("#version 120"),12,"#version 130\n#extension GL_ARB_shading_language_420pack : require");
    for(const auto &item: {std::pair<std::string,std::string>{"uniform sampler2D eight_bit_image;","layout(binding=0) uniform sampler2D eight_bit_image;"},
                           {"uniform sampler1D palette;","layout(binding=1) uniform sampler1D palette;"}}) {
      patched.replace(patched.find(item.first),item.first.size(),item.second);
    }
    GLuint fixed=program(vs,patched);bool fixedBefore=validate(fixed);std::string fixedLog=log(fixed,true);
    int fixedUnits[2]={sampler(fixed,"eight_bit_image"),sampler(fixed,"palette")};
    auto fixedPixels=render(fixed);size_t differences=0,expectedDifferences=0;
    for(size_t i=0;i<oldPixels.size();i++)differences+=oldPixels[i]!=fixedPixels[i];
    for(size_t i=0;i<fixedPixels.size();i++)expectedDifferences+=fixedPixels[i]!=palette[i];
    GLenum error=glGetError();
    if(argc>1) { std::ofstream f(argv[1]);f<<patched; }
    std::cout<<"{\n  \"renderer\": "<<quote(reinterpret_cast<const char*>(glGetString(GL_RENDERER)))
      <<",\n  \"gl_version\": "<<quote(reinterpret_cast<const char*>(glGetString(GL_VERSION)))
      <<",\n  \"glsl_version\": "<<quote(reinterpret_cast<const char*>(glGetString(GL_SHADING_LANGUAGE_VERSION)))
      <<",\n  \"old_first_validation\": "<<(oldBefore?"true":"false")
      <<",\n  \"old_initial_samplers\": ["<<oldUnits[0]<<","<<oldUnits[1]<<"]"
      <<",\n  \"old_validation_log\": "<<quote(oldLog)
      <<",\n  \"old_after_upload_validation\": "<<(oldAfter?"true":"false")
      <<",\n  \"fixed_first_validation\": "<<(fixedBefore?"true":"false")
      <<",\n  \"fixed_initial_samplers\": ["<<fixedUnits[0]<<","<<fixedUnits[1]<<"]"
      <<",\n  \"fixed_validation_log\": "<<quote(fixedLog)
      <<",\n  \"old_fixed_rgba_differences\": "<<differences
      <<",\n  \"expected_palette_rgba_differences\": "<<expectedDifferences
      <<",\n  \"gl_error\": "<<error<<"\n}\n";
    eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
    eglDestroyContext(display,context);eglDestroySurface(display,surface);eglTerminate(display);
    return !(!oldBefore&&oldAfter&&fixedBefore&&!differences&&!expectedDifferences&&error==GL_NO_ERROR);
  } catch(const std::exception &e) { std::cerr<<e.what()<<'\n';return 2; }
}
