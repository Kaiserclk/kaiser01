/*
 * Copyright 2016 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/common/configuration_file_resolver.h"

#include <fstream>
#include <iostream>
#include <streambuf>

#include <string>

#include "cartographer/common/config.h"
#include "glog/logging.h"

#include <string>
//#include <cryptopp/aes.h>
//#include <cryptopp/filters.h>
//#include <cryptopp/modes.h>
//#include <cryptopp/hex.h>
//#include <cryptopp/base64.h>

#include <regex>

#include <vector>
#include <iomanip>
#include <openssl/evp.h>
#include <openssl/aes.h>
#include <openssl/rand.h>



namespace cartographer {
namespace common {

ConfigurationFileResolver::ConfigurationFileResolver(
    const std::vector<std::string>& configuration_files_directories)
    : configuration_files_directories_(configuration_files_directories) {
  configuration_files_directories_.push_back(kConfigurationFilesDirectory);
}


const int AES_KEY_SIZE = 256; 
const int MY_AES_BLOCK_SIZE = 16;

void print_hex(const std::string &label, const std::vector<unsigned char> &data) {
    std::cout << label << ": ";
    for (unsigned char byte : data) {
        std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte);
    }
    std::cout << std::dec << std::endl;
}


bool load_key_iv(const std::string &filename, std::vector<unsigned char> &key, std::vector<unsigned char> &iv) {
    std::ifstream file(filename, std::ios::binary);
    if (!file) {
        std::cerr << "Failed to open file for reading: " << filename << std::endl;
        return false;
    }
    key.resize(AES_KEY_SIZE / 8);
    iv.resize(MY_AES_BLOCK_SIZE);
    file.read(reinterpret_cast<char *>(key.data()), key.size());
    file.read(reinterpret_cast<char *>(iv.data()), iv.size());
    file.close();
    return true;
}

bool decrypt(const std::vector<unsigned char> &input, const std::vector<unsigned char> &key, const std::vector<unsigned char> &iv, std::string &output) {
    EVP_CIPHER_CTX *ctx = EVP_CIPHER_CTX_new();
    if (!ctx) {
        std::cerr << "Failed to create cipher context." << std::endl;
        return false;
    }

    if (1 != EVP_DecryptInit_ex(ctx, EVP_aes_256_cbc(), NULL, key.data(), iv.data())) {
        std::cerr << "Decryption initialization failed." << std::endl;
        EVP_CIPHER_CTX_free(ctx);
        return false;
    }

    std::vector<unsigned char> plaintext(input.size());
    int len = 0, plaintext_len = 0;

    if (1 != EVP_DecryptUpdate(ctx, plaintext.data(), &len, input.data(), input.size())) {
        std::cerr << "Decryption failed." << std::endl;
        EVP_CIPHER_CTX_free(ctx);
        return false;
    }
    plaintext_len = len;

    if (1 != EVP_DecryptFinal_ex(ctx, plaintext.data() + len, &len)) {
        std::cerr << "Final decryption step failed." << std::endl;
        EVP_CIPHER_CTX_free(ctx);
        return false;
    }
    plaintext_len += len;
    plaintext.resize(plaintext_len);

    output = std::string(plaintext.begin(), plaintext.end());

    EVP_CIPHER_CTX_free(ctx);
    return true;
}


std::string ConfigurationFileResolver::GetFullPathOrDie(
    const std::string& basename) {
    
  for (const auto& path : configuration_files_directories_) {
    const std::string filename = path + "/" + basename;
    std::ifstream stream(filename.c_str());
    if (stream.good()) {
      LOG(INFO) << "Found '" << filename << basename << "'.";
      return filename;
    }
  }
  LOG(FATAL) << "File '" << basename << "' was not found.";
  return "";
}

std::string ConfigurationFileResolver::GetKeyPathOrDie(
    const std::string& basename) {
    
  for (const auto& path : configuration_files_directories_) {
    const std::string filename = path + "/" + basename + "key.key";
    std::ifstream stream(filename.c_str());
    if (stream.good()) {
      LOG(INFO) << "Found '" << filename <<"'.";
      return filename;
    }
  }
  LOG(FATAL) << "File '" << basename << "' was not found.";
  return "";
}

std::string readFile(const std::string &filePath) {
    std::ifstream file(filePath, std::ios::in | std::ios::binary);
    if (!file) {
        throw std::runtime_error("无法打开文件：" + filePath);
    }
    return std::string((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
}


std::string removeFileExtension(const std::string& filename) {

    std::regex extensionPattern(R"(^(.*?)(\.[^.]*)?$)");
    std::smatch match;

    if (std::regex_match(filename, match, extensionPattern)) {
        return match[1]; 
    }
    return filename;            
}


std::string ConfigurationFileResolver::GetFileContentOrDie(
    const std::string& basename) {
    
  
    
  CHECK(!basename.empty()) << "File basename cannot be empty." << basename;
  
  const std::string filename = GetFullPathOrDie(basename);
  
  
  std::string decrypted_file;
  
  
  if(basename == "script_renamed.lua" || basename == "script_renamed_localization.lua"){
  
      std::string filenameWithoutExtension = removeFileExtension(filename);
      std::vector<unsigned char> key_, iv_;
      const std::string key_file = filenameWithoutExtension + ".key";
  
      const std::string encrypted_file = filenameWithoutExtension + ".enc";
  
      decrypted_file = filenameWithoutExtension + ".lua";

       if (!load_key_iv(key_file, key_, iv_)) {
        ;
      }
      
      std::ifstream encrypted_input(encrypted_file, std::ios::binary);
      if (!encrypted_input) {
          LOG(INFO) << "encrypted_input err" ;
        
       }
    
      std::vector<unsigned char> encrypted_file_content((std::istreambuf_iterator<char>(encrypted_input)), std::istreambuf_iterator<char>());
      encrypted_input.close();
  
      std::string decrypted_content;
      if (!decrypt(encrypted_file_content, key_, iv_, decrypted_content)) {
            LOG(INFO) << "decrypt err" ;
      }
  
    
      std::ofstream decrypted_output(decrypted_file, std::ios::binary);
        if (!decrypted_output) {
            LOG(INFO) << "decrypted_output" ;
      }
      decrypted_output << decrypted_content;
      decrypted_output.close();
      
  }
    
  std::ifstream stream(filename.c_str());
  
  std::string lua_stream = std::string((std::istreambuf_iterator<char>(stream)),
                     std::istreambuf_iterator<char>());
                     
                     
  if(basename == "script_renamed.lua" || basename == "script_renamed_localization.lua"){
  
      std::string decrypted_content_clear;
      
      std::ofstream decrypted_output_clear(decrypted_file, std::ios::binary);
        if (!decrypted_output_clear) {
            LOG(INFO) << "*decrypted_output_clear" ;
      }
      decrypted_output_clear << decrypted_content_clear;
      decrypted_output_clear.close();
  }
                     
  return lua_stream;
}

}  // namespace common
}  // namespace cartographer
