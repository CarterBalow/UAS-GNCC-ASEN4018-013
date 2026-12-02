function f = Field(set_name, design)
% Field - valid struct field name from a gain-set name + design
f = matlab.lang.makeValidName([set_name '_' design]);
end
