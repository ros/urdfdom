/*********************************************************************
* Software License Agreement (BSD License)
*
*  Copyright (c) 2008, Willow Garage, Inc.
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*   * Redstributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/* Author: Wim Meeussen */

#include "urdf_parser/urdf_parser.hpp"
#include <iostream>
#include <fstream>
#include <string>

#ifdef _WIN32
#include <process.h>
#else
#include <cerrno>
#include <sys/wait.h>
#include <unistd.h>
#endif

using namespace urdf;
using namespace std;

void addChildLinkNames(LinkConstSharedPtr link, ofstream& os)
{
  os << "\"" << link->name << "\" [label=\"" << link->name << "\"];" << endl;
  for (std::vector<LinkSharedPtr>::const_iterator child = link->child_links.begin(); child != link->child_links.end(); ++child)
    addChildLinkNames(*child, os);
}

void addChildJointNames(LinkConstSharedPtr link, ofstream& os)
{
  double r, p, y;
  for (std::vector<LinkSharedPtr>::const_iterator child = link->child_links.begin(); child != link->child_links.end(); ++child){
    (*child)->parent_joint->parent_to_joint_origin_transform.rotation.getRPY(r,p,y);
    os << "\"" << link->name << "\" -> \"" << (*child)->parent_joint->name
       << "\" [label=\"xyz: "
       << (*child)->parent_joint->parent_to_joint_origin_transform.position.x << " "
       << (*child)->parent_joint->parent_to_joint_origin_transform.position.y << " "
       << (*child)->parent_joint->parent_to_joint_origin_transform.position.z << " "
       << "\\nrpy: " << r << " " << p << " " << y << "\"]" << endl;
    os << "\"" << (*child)->parent_joint->name << "\" -> \"" << (*child)->name << "\"" << endl;
    addChildJointNames(*child, os);
  }
}


void printTree(LinkConstSharedPtr link, string file)
{
  std::ofstream os;
  os.open(file.c_str());
  os << "digraph G {" << endl;

  os << "node [shape=box];" << endl;
  addChildLinkNames(link, os);

  os << "node [shape=ellipse, color=blue, fontcolor=blue];" << endl;
  addChildJointNames(link, os);

  os << "}" << endl;
  os.close();
}

#ifdef _WIN32
std::string quoteWindowsArg(const std::string& arg)
{
  std::string quoted;
  quoted.reserve(arg.size() + 2);
  quoted.push_back('"');
  size_t backslashes = 0;
  for (char c : arg) {
    if (c == '\\') {
      ++backslashes;
    } else if (c == '"') {
      quoted.append(backslashes * 2 + 1, '\\');
      quoted.push_back('"');
      backslashes = 0;
    } else {
      quoted.append(backslashes, '\\');
      backslashes = 0;
      quoted.push_back(c);
    }
  }
  quoted.append(backslashes * 2, '\\');
  quoted.push_back('"');
  return quoted;
}
#endif

int runDot(const std::string& gv_file, const std::string& pdf_file)
{
#ifdef _WIN32
  std::string gv_arg = quoteWindowsArg(gv_file);
  std::string pdf_arg = quoteWindowsArg(pdf_file);
  const char* args[] = {"dot", "-Tpdf", gv_arg.c_str(), "-o", pdf_arg.c_str(), nullptr};
  return static_cast<int>(_spawnvp(_P_WAIT, "dot", args));
#else
  char dot_cmd[] = "dot";
  char flag_type[] = "-Tpdf";
  char flag_out[] = "-o";
  std::string gv_arg = gv_file;
  std::string pdf_arg = pdf_file;
  char* args[] = {dot_cmd, flag_type, &gv_arg[0], flag_out, &pdf_arg[0], nullptr};

  pid_t pid = fork();
  if (pid < 0) {
    return -1;
  }
  if (pid == 0) {
    execvp(dot_cmd, args);
    _exit(127);
  }

  int status = 0;
  while (waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) {
      return -1;
    }
  }
  if (WIFEXITED(status)) {
    return WEXITSTATUS(status);
  }
  return -1;
#endif
}



int main(int argc, char** argv)
{
  if (argc < 2 || argc > 3) {
    std::cerr << "Usage: urdf_to_graphviz input.xml [OUTPUT]"
              << "  Will create either $ROBOT_NAME.gv & $ROBOT_NAME.pdf in CWD"
              << "  or OUTPUT.gv & OUTPUT.pdf." << std::endl;
    return -1;
  }

  // get the entire file
  std::string xml_string;
  std::fstream xml_file(argv[1], std::fstream::in);
  while ( xml_file.good() )
  {
    std::string line;
    std::getline( xml_file, line);
    xml_string += (line + "\n");
  }
  xml_file.close();

  ModelInterfaceSharedPtr robot = parseURDF(xml_string);
  if (!robot){
    std::cerr << "ERROR: Model Parsing the xml failed" << std::endl;
    return -1;
  }

  string output = robot->getName();
  if (argc == 3)
    output = argv[2];

  const string gv_file = output + ".gv";
  const string pdf_file = output + ".pdf";

  // print entire tree to file
  printTree(robot->getRoot(), gv_file);
  cout << "Created file " << gv_file << endl;

  if (runDot(gv_file, pdf_file) == 0)
    cout << "Created file " << pdf_file << endl;
  else
    cout << "There was an error executing 'dot -Tpdf " << gv_file << " -o " << pdf_file << "'" << endl;
  return 0;
}
